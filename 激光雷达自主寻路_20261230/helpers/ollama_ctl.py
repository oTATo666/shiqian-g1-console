# -*- coding: utf-8 -*-
"""ollama 管理器：只用 GPU，绝不回退 CPU

为什么需要这个文件
------------------
2026-12-11 踩过的坑，一条条记下来，别再踩第二次：

1. **ollama 默认开着 Vulkan，它会把 CUDA 后端挤掉。**
   现象：`llama-server --list-devices` 有时能列出 GPU，有时是 `(none)`；
   正式加载时报 `load_backend: failed to load ggml-cuda.dll: `（错误信息是**空的**），
   然后进程 exit 5，接口返回 500。
   → 修法：`OLLAMA_VULKAN=0`。加上之后立刻 `offloaded 33/33 layers to GPU`。

2. **绝对不能让它回退 CPU。** CPU 跑 9B 是 200 秒一次、把整机拖死。
   宁可报错说"没 GPU"，也不能"默默降级跑起来"。
   → 本文件所有启动路径都强制要求 `OLLAMA_VULKAN=0`，
     并在加载后用 `/api/ps` 确认 `size_vram > 0`；
     如果发现模型在 CPU 上（size_vram==0），**主动卸载并报错**。

3. **上下文别开太大。** `OLLAMA_CONTEXT_LENGTH` 曾经是 65536，
   光 KV cache 就吃掉一大块显存。接待场景 2048 足够。
   → 已写 `OLLAMA_CONTEXT_LENGTH=2048`。

4. **模型换了要重新确认能不能装下。**
   qwen3:8b(5.2G) 能跑；qwen3.5:9b(5.6G + 921MB 视觉 projector) 更重，
   RTX 4060 Laptop 只有 8 GB 显存、可用 6.9 GB —— 刚好够，但没余量。
"""
from __future__ import annotations

import json
import os
import shutil
import subprocess
import time
import urllib.error
import urllib.request

def _find_ollama_exe():
    env = os.environ.get("G1_OLLAMA_EXE")
    if env:
        return env
    found = shutil.which("ollama")
    if found:
        return found
    for root in (
        os.path.join(os.environ.get("LOCALAPPDATA", ""), "Programs", "Ollama", "ollama.exe"),
        os.path.join(os.environ.get("ProgramFiles", ""), "Ollama", "ollama.exe"),
    ):
        if root and os.path.isfile(root):
            return root
    return os.path.join(os.path.expanduser("~"), "AppData", "Local", "Programs", "Ollama", "ollama.exe")


OLLAMA_EXE = _find_ollama_exe()
BASE = os.environ.get("G1_OLLAMA_BASE", "http://127.0.0.1:11434").rstrip("/")
LIB = os.environ.get(
    "G1_OLLAMA_LIB",
    os.path.join(os.path.dirname(OLLAMA_EXE), "lib", "ollama"))

# ★★★ 本机 ollama 在 Windows 上的两个结构性坑（2026-12-11 彻底查清）★★★
#
# 坑 A：CUDA backend 放错了层级，ollama 永远加载不到它
#   目录布局是 lib/ollama/ggml.dll + lib/ollama/cuda_v13/ggml-cuda.dll。
#   llama-server.exe 找 backend 是**只在自己同级目录**扫，
#   所以 cuda_v13 里的 ggml-cuda.dll 从来没被发现过 →
#   `--list-devices` 只回 `(none)` → 加载时 `exit status 5`。
#   ★ 而 ggml-cuda.dll 依赖的 cudart64_13/cublas64_13 也必须在同一目录，
#     因为 Windows 的 DLL 搜索优先从 exe 同级开始。
#   → 修法：把 cuda_v13 的 ggml-cuda.dll + 依赖全拷到主目录（见 repair_backends）。
#
# 坑 B：ollama 会按目录名扫描"后端目录"，AMD 的 rocm 会把 CUDA 挤掉
#   日志里能看到 `libdirs=ollama,rocm_v7_1` —— 本机是 NVIDIA，
#   却被塞了 AMD 的 HIP 后端路径，于是 CUDA 走不通。
#   ★ 改名成 rocm_v7_1.disabled **没用**，它照样扫到。
#     必须整个目录移出 lib/ollama。
#   → 修法：把非本机架构的后端目录移到 lib/ 外层（不删，可还原）。

# CUDA 后端需要的全部文件（从 cuda_v13 拷到主目录）
_CUDA_FILES = [
    "ggml-cuda.dll",
    "cudart64_13.dll", "cublas64_13.dll", "cublasLt64_13.dll",
    "nvrtc64_130_0.dll", "nvrtc-builtins64_130.dll", "nvJitLink_130_0.dll",
    "msvcp140.dll", "msvcp140_1.dll", "msvcp140_2.dll",
    "msvcp140_atomic_wait.dll", "msvcp140_codecvt_ids.dll",
    "vccorlib140.dll", "vcruntime140.dll", "vcruntime140_1.dll",
    "vcruntime140_threads.dll", "concrt140.dll",
]

# 本机是 NVIDIA → 这些非 CUDA 后端必须挪出去，否则 ollama 会误选
_FOREIGN_BACKENDS = ["rocm_v7_1", "vulkan"]


def repair_backends():
    """把 ollama 的 backend 目录布局修好。幂等，每次启动都调。

    返回 (changed, msgs)。changed=True 表示改过，需要重启 ollama 才生效。

    ★ 为什么必须做成自动：这是 ollama 安装包本身在 Windows 上的
      打包问题，不是我们的 bug。但它每次**重装/升级**都会把布局改回去，
      所以不能"手工修一次就完事"，必须每次启动都检查。
    """
    msgs, changed = [], False
    cuda = os.path.join(LIB, "cuda_v13")

    # ---- A) 非本机架构的后端先挪走 ----
    for name in _FOREIGN_BACKENDS:
        src = os.path.join(LIB, name)
        if not os.path.isdir(src):
            continue
        dst = os.path.join(os.path.dirname(LIB), "_%s_disabled" % name)
        try:
            if os.path.isdir(dst):
                shutil.rmtree(dst)
            shutil.move(src, dst)
            msgs.append(f"挪走非CUDA后端 {name}")
            changed = True
        except Exception as e:  # noqa: BLE001
            msgs.append(f"挪走 {name} 失败：{type(e).__name__}")

    # ---- B) CUDA 的 dll 必须和 llama-server.exe 同级 ----
    if os.path.isdir(cuda):
        for f in _CUDA_FILES:
            s = os.path.join(cuda, f)
            d = os.path.join(LIB, f)
            if not os.path.exists(s):
                continue
            if os.path.exists(d) and os.path.getsize(d) == os.path.getsize(s):
                continue      # 已就位
            try:
                shutil.copy2(s, d)
                msgs.append(f"补 {f}")
                changed = True
            except Exception as e:  # noqa: BLE001
                msgs.append(f"拷 {f} 失败：{type(e).__name__}")
    else:
        msgs.append("找不到 cuda_v13 目录（ollama 没装 CUDA 后端？）")
    return changed, msgs


def cuda_ready():
    """CUDA 后端是否**真的能被 llama-server 看见**。

    ★ 判据是 llama-server 自己报出来的设备列表，不是"文件存在"。
      文件都在、DLL 也能被 Python 加载，llama-server 照样可能看不见它 ——
      这正是坑 A 的表现。只有它自己列出来 CUDA0 才算数。
    """
    exe = os.path.join(LIB, "llama-server.exe")
    if not os.path.exists(exe):
        return False, "找不到 llama-server.exe"
    env = dict(os.environ)
    env.pop("CUDA_VISIBLE_DEVICES", None)
    for k in list(env):
        if k.lower() in ("http_proxy", "https_proxy", "all_proxy"):
            env.pop(k, None)
    try:
        r = subprocess.run([exe, "--list-devices"], cwd=LIB, env=env,
                           capture_output=True, text=True, timeout=60,
                           creationflags=0x08000000,
                           encoding="utf-8", errors="replace")
    except Exception as e:  # noqa: BLE001
        return False, f"探测失败：{type(e).__name__}"
    out = (r.stdout or "") + (r.stderr or "")
    if "CUDA0" in out:
        # 抓一行给界面看
        for line in out.splitlines():
            if "CUDA0" in line:
                return True, line.strip()[:90]
        return True, "CUDA0 可用"
    return False, f"llama-server 看不到 CUDA（rc={r.returncode}）：{out.strip()[:80]}"

# ★ 强制项，且不可被外部覆盖成"允许 CPU"。
#   写在这里而不是只在 shell 里 export，是因为 .bat 双击启动时
#   shell 变量根本不存在。
FORCED_ENV = {
    "OLLAMA_VULKAN": "0",          # 关键：不关它 CUDA 后端加载不了
    "OLLAMA_CONTEXT_LENGTH": "2048",
    # ★ -1 = 永不卸载。用户要求「模型搞成常驻，不用休眠，避免需要唤醒」。
    #   原来 10m 意味着一刻钟没人说话，5.6 GB 权重就要重新搬一遍显存，
    #   现场表现为"第一句话要等 10 秒"，很突兀。
    #   代价：一直占 4.2 GB 显存。本机 8 GB、没有别的 GPU 任务，值得。
    "OLLAMA_KEEP_ALIVE": "-1",
    "OLLAMA_HOST": "127.0.0.1:11434",
    "OLLAMA_MODELS": os.environ.get("OLLAMA_MODELS", r"D:\Ollama\models"),
}


def _get(path, timeout=3.0):
    with urllib.request.urlopen(f"{BASE}{path}", timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


def alive(timeout=2.0):
    """ollama 服务在不在。"""
    try:
        _get("/api/tags", timeout=timeout)
        return True
    except Exception:  # noqa: BLE001
        return False


def models():
    """已下载的模型名列表。"""
    try:
        d = _get("/api/tags", timeout=4.0)
        return [m.get("name") for m in (d.get("models") or []) if m.get("name")]
    except Exception:  # noqa: BLE001
        return []


def loaded():
    """当前**已加载进内存/显存**的模型，含 GPU 占比。

    返回 [{"name":.., "size":.., "size_vram":.., "on_gpu":bool, "gpu_pct":int}]

    ★ `size_vram == 0` 就是"跑在 CPU 上"。这是本文件唯一可信的判据，
      不能靠"接口返回 200 了所以应该没问题"来推断。
    """
    try:
        d = _get("/api/ps", timeout=4.0)
    except Exception:  # noqa: BLE001
        return []
    out = []
    for m in (d.get("models") or []):
        size = int(m.get("size") or 0)
        vram = int(m.get("size_vram") or 0)
        out.append({
            "name": m.get("name"),
            "size": size,
            "size_vram": vram,
            "on_gpu": vram > 0,
            "gpu_pct": int(round(100.0 * vram / size)) if size else 0,
        })
    return out


def unload(name=None):
    """把模型从显存里卸掉（keep_alive=0）。"""
    ms = [name] if name else [m["name"] for m in loaded()]
    for n in ms:
        if not n:
            continue
        try:
            body = json.dumps({"model": n, "keep_alive": 0}).encode("utf-8")
            req = urllib.request.Request(f"{BASE}/api/generate", data=body,
                                         headers={"Content-Type": "application/json"},
                                         method="POST")
            urllib.request.urlopen(req, timeout=15).read()
        except Exception:  # noqa: BLE001
            pass


def start(wait=40.0):
    """启动 ollama 服务（带强制 GPU-only 环境）。

    返回 (ok, msg)。已经在跑就直接返回 True —— 但**要先确认它是不是
    用正确环境起的**，否则会出现"服务在、但用 CPU"的假成功。

    ★ 启动前必须先 repair_backends()：ollama 在 Windows 上的后端布局
      是坏的（CUDA dll 在子目录里 llama-server 找不到，加上 AMD 后端
      会抢占选择）。不修这一层，光设 OLLAMA_VULKAN=0 完全没用 ——
      模型会一直 exit status 5，而且日志里只给一句空报错。
    """
    changed, msgs = repair_backends()
    if msgs:
        print("[ollama] " + "；".join(msgs))

    if alive():
        st = loaded()
        cpu_models = [m for m in st if not m["on_gpu"]]
        if cpu_models:
            names = ", ".join(m["name"] or "?" for m in cpu_models)
            unload()
            # 布局刚修过的话，让上层重启一次就好；这里如实说明
            hint = "（后端布局刚修好，请重启 ollama）" if changed else ""
            return False, (f"ollama 已在跑，但 {names} 落在 CPU 上 —— "
                           f"已卸载{hint}")
        if changed:
            return False, "后端布局已修好，但 ollama 还在用旧布局 —— 请重启一次"
        return True, "ollama 已在运行"

    if not os.path.exists(OLLAMA_EXE):
        return False, f"找不到 ollama：{OLLAMA_EXE}"

    env = dict(os.environ)
    env.update(FORCED_ENV)
    # 清掉可能让人误开 CPU 的开关
    env.pop("OLLAMA_LLM_LIBRARY_CPU", None)
    # ★ CUDA_VISIBLE_DEVICES 留空/不设。设成 "0" 会让 llama-server
    #   在 --list-devices 阶段直接 exit 5（本机实测）。
    env.pop("CUDA_VISIBLE_DEVICES", None)
    # 代理会把 ollama 的子进程探测搞出异常，顺手清掉
    for k in list(env):
        if k.lower() in ("http_proxy", "https_proxy", "all_proxy"):
            env.pop(k, None)

    try:
        # ★ 用 CREATE_NO_WINDOW 而不是 DETACHED_PROCESS：
        #   DETACHED 会让子进程自己申请控制台 → 屏幕上闪一个黑框，
        #   前台焦点被抢走，正在打字就被打断。
        #   CREATE_NO_WINDOW 给它一个不显示的控制台，效果一样但没窗口。
        p = subprocess.Popen([OLLAMA_EXE, "serve"], env=env,
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                             stdin=subprocess.DEVNULL,
                             creationflags=0x08000000 | 0x00000200,
                             close_fds=True)
    except Exception as e:  # noqa: BLE001
        return False, f"启动失败：{type(e).__name__}: {e}"

    t0 = time.time()
    while time.time() - t0 < wait:
        time.sleep(0.8)
        if alive():
            ok, detail = cuda_ready()
            if not ok:
                return False, f"ollama 起来了，但 CUDA 不可用：{detail}"
            return True, f"ollama 已启动（pid={p.pid}）{detail}"
        if p.poll() is not None:
            return False, f"ollama 启动后立即退出 rc={p.returncode}"
    return False, f"{wait:.0f}s 内没起来"


def stop(wait=15.0):
    """停掉 ollama 和它拉起的 llama-server。

    ★ 为什么要连 llama-server 一起停：ollama 退出后子进程有时会残留，
      残留的 llama-server 占着显存和端口，下次加载会莫名其妙失败。
    """
    if os.name != "nt":
        return False, "只支持 Windows"
    try:
        # ★ creationflags=CREATE_NO_WINDOW：taskkill 自己也会弹一个黑框，
        #   每次启动 ollama 都会闪一下，很烦。
        subprocess.run(["taskkill", "/F", "/IM", "llama-server.exe"],
                       capture_output=True, timeout=10,
                       creationflags=0x08000000)
        subprocess.run(["taskkill", "/F", "/IM", "ollama.exe"],
                       capture_output=True, timeout=10,
                       creationflags=0x08000000)
    except Exception as e:  # noqa: BLE001
        return False, f"停止失败：{type(e).__name__}"
    t0 = time.time()
    while time.time() - t0 < wait:
        if not alive(timeout=1.0):
            return True, "ollama 已停止"
        time.sleep(0.5)
    return False, "停止超时（进程可能还在）"


def warmup(model=None, timeout=240.0):
    """预热：真正跑一次推理，确认**在 GPU 上**且能出话。

    为什么必须预热：
      · 冷启动第一次要几十秒（把 5.6 GB 权重搬到显存）
      · 更重要的：这是唯一能验证"到底在 GPU 还是 CPU"的时机。
        只看 200 响应不行 —— CPU 也能返回 200，只是慢 10 倍。
    """
    ms = models()
    m = model or (ms[0] if ms else "")
    if not m:
        return False, "没有可用模型（先 ollama pull）"
    body = json.dumps({
        "model": m,
        "messages": [{"role": "user", "content": "回答一个字：好\n/no_think"}],
        "stream": False,
        "think": False,          # ★ qwen3/3.5 必须关思考，否则 content 为空
        # ★ -1 = 这个模型永不卸载。写在请求里比只靠环境变量可靠：
        #   环境变量只在 ollama **启动时**读取，若它已在跑就完全不生效。
        "keep_alive": -1,
        "options": {"num_predict": 8, "temperature": 0},
    }).encode("utf-8")
    # ★ 走 /api/chat 而不是 /v1/chat/completions：
    #   /v1/ 是 OpenAI 兼容层，qwen3.5 的 thinking 关不干净；
    #   原生 /api/chat 配 think:false + 提示词末尾 /no_think 才稳。
    req = urllib.request.Request(f"{BASE}/api/chat", data=body,
                                 headers={"Content-Type": "application/json"},
                                 method="POST")
    t0 = time.time()
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            d = json.loads(r.read().decode("utf-8"))
    except Exception as e:  # noqa: BLE001
        return False, f"预热失败：{type(e).__name__}: {e}"
    dt = time.time() - t0

    # ★ 必须真的读到 content。qwen3 有个坑：请求成功、返回 200，
    #   但内容全在 message.thinking 里、content 是空串。
    #   只看 HTTP 200 会得出"预热成功"的假结论。
    msg = (d or {}).get("message") or {}
    txt = (msg.get("content") or "").strip()
    think = (msg.get("thinking") or "").strip()
    if not txt:
        return False, (f"预热请求成功但 content 为空"
                       f"（thinking {len(think)} 字节）—— 检查 /no_think 是否生效")

    st = loaded()
    if not st:
        return False, "预热后没有已加载模型（可能瞬间被卸载）"
    bad = [x for x in st if not x["on_gpu"]]
    if bad:
        unload()
        return False, (f"✗ 模型落在 CPU 上（size_vram=0）——已卸载。"
                       f"跑 repair_backends() 并重启 ollama")
    top = st[0]
    return True, (f"✓ GPU 就绪 {top['name']} "
                  f"{top['gpu_pct']}% 在显存（{top['size_vram'] // 1048576} MB），"
                  f"冷启 {dt:.1f}s，输出 {txt!r}")


def status():
    """给界面用的一站式状态。"""
    up = alive()
    ms = models() if up else []
    st = loaded() if up else []
    gpu_ok = bool(st) and all(x["on_gpu"] for x in st)
    return {
        "up": up, "models": ms, "loaded": st,
        "gpu_only": gpu_ok, "base": BASE,
        "msg": ("未运行" if not up else
                ("没有模型" if not ms else
                 ("未加载（点预热）" if not st else
                  ("✓ 全部在 GPU" if gpu_ok else "⚠ 有模型在 CPU 上")))),
    }


def ensure(warm=True):
    """一站式保证「ollama 在跑 + CUDA 可用 + 模型在 GPU」。

    ★ 这是给软件启动时调的唯一入口。它会自己判断要不要重启：
      ollama 进程可能是**上次用坏布局启动的**，光修文件不重启没用 ——
      实测过：文件都修好了、cuda_ready() 也说 OK，但跑着的旧进程
      照样 exit status 5，因为它在启动时已经把错误的后端路径记进内存了。

    返回 (ok, msg)。ok=False 时上层应降级（小票走原话截断），
    但**不要阻止接待软件启动** —— 没有大模型接待流程照样能跑。
    """
    changed, msgs = repair_backends()

    restarted = False
    if alive():
        cok, cdetail = cuda_ready()
        if changed or not cok:
            # 布局刚变 / 旧进程 CUDA 不通 → 必须重启
            why = "布局已修复" if changed else f"CUDA 不通（{cdetail}）"
            stop()
            restarted = True
            ok, msg = start()
            if not ok:
                return False, f"重启失败（{why}）：{msg}"
        else:
            ok, msg = True, "ollama 已在运行"
    else:
        ok, msg = start()
        if not ok:
            return False, msg

    if not warm:
        return ok, msg

    wok, wmsg = warmup()
    if not wok:
        return False, wmsg
    tag = "（已重启）" if restarted else ""
    return True, wmsg + tag