# -*- coding: utf-8 -*-
"""时迁能力桥：把"大模型 / 小票 / 核销"接进接待软件

为什么单独一个文件
------------------
这三样能力**早就在时迁主控台里写好了**（modules/llm_engine.py、
modules/ticket_manager.py、modules/redemption_manager.py），
但它们是给主控台那条语音链路用的：靠 DDS 语音、靠 config.yaml、靠相对路径。

接待软件是另一个进程、另一个工作目录。直接 import 会因为
`from modules.security_vault import ...` 这类相对包名和 `data/*.csv`
的相对路径全部失败。

所以这里只做**三件事**：
  1. 把时迁目录塞进 sys.path，并在切目录的瞬间 chdir 进去，
     import 完再切回来（它内部大量用相对 data/ 路径）
  2. 包一层「失败不影响主流程」的接口
  3. 把"大模型提炼记忆点 + 发小票"合成一次调用

★ 设计原则：**任何一项能力缺失，接待流程都必须照常跑完**。
  现场最怕的是"打印机没连上，整个导览卡住"。所以这里所有函数
  都是 try/except 包到底，失败只返回 ok=False + 原因，不抛。

用法
----
    from helpers.shiqian_bridge import ShiqianKit
    kit = ShiqianKit()
    print(kit.health())                  # 各项能力是否可用
    r = kit.remember_and_issue("我叫小王，喜欢打篮球")
    # r = {"ok":True, "memory":"小王 篮球", "ticket":{...}, "source":"local"}
"""
from __future__ import annotations

import os
import sys
import threading
import time

# 时迁主控台目录（中文名，只在 Python 里拼，不经过 cmd）
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SHIQIAN = os.path.join(ROOT, "时迁主控台_1.1.0_便携版", "shiqian_v9")

# 本地大模型（Ollama，OpenAI 兼容接口）
# ★ 为什么不直接用 modules/llm_engine.py 的 DualLLMRouter：
#   它依赖 SecurityVault → 依赖 cryptography。而 cryptography 是**按 Python
#   版本编译**的，便携版 runtime 是 3.14、我们跑机器人的环境是 3.10，
#   拷不过去；临时 pip 编译又慢又容易失败。
#   但**本地 ollama 根本不需要 API Key** —— 密钥只是给云端通道用的。
#   所以这里直接讲 /v1/chat/completions，零额外依赖（只要 requests）。
#   云端 Key 那条路仍然留着（DualLLMRouter 能起来就用它）。
OLLAMA_BASE = os.environ.get("G1_OLLAMA_BASE", "http://127.0.0.1:11434")
OLLAMA_MODEL = os.environ.get("G1_OLLAMA_MODEL", "")

# 提示词：和时迁主控台 llm_engine 的目标一致 —— 8~15 字记忆点
# ★ `/no_think` 不能省。这个模型的 chat template 只有 `{{ .Prompt }}`，
#   是裸模板，`think:false` 单独用不足以压住思考；加上 `/no_think`
#   才真正关掉。实测：不加 → 300 个 token 全花在思考、content 为空；
#   加 → 0.4 秒出正文、thinking 长度 0。
MEM_PROMPT = (
    "把访客这句话提炼成一个 8~15 字的记忆点，第三人称、具体、可复述。\n"
    "只输出记忆点本身，不要解释、不要引号、不要句号。\n"
    "/no_think\n"
    "访客说："
)

_lock = threading.RLock()
_loaded = {"done": False, "err": "", "mods": {}}


def _ensure_importable():
    """把时迁目录加到 sys.path，并在导入期间 chdir 进去。

    ★ 为什么必须 chdir：它内部 config.yaml 里写的是 `data/codes.csv`
      这种**相对路径**，而相对路径是相对当前工作目录解析的。
      不 chdir 就会在 G1 根目录下新建一个空的 data/，看起来"码池是空的"。
      import 完必须 chdir 回去，否则后面我们自己写 output/ 会写错地方。
    """
    with _lock:
        if _loaded["done"]:
            return _loaded
        if not os.path.isdir(SHIQIAN):
            _loaded.update(done=True, err=f"时迁目录不存在：{SHIQIAN}")
            return _loaded
        cwd = os.getcwd()
        try:
            if SHIQIAN not in sys.path:
                sys.path.insert(0, SHIQIAN)
            os.chdir(SHIQIAN)
            mods = {}
            try:
                from modules.security_vault import SecurityVault  # noqa: PLC0415
                mods["SecurityVault"] = SecurityVault
            except Exception as e:  # noqa: BLE001
                mods["_vault_err"] = f"{type(e).__name__}: {e}"
            try:
                from modules.llm_engine import DualLLMRouter  # noqa: PLC0415
                mods["DualLLMRouter"] = DualLLMRouter
            except Exception as e:  # noqa: BLE001
                mods["_llm_err"] = f"{type(e).__name__}: {e}"
            try:
                from modules.ticket_manager import TicketManager  # noqa: PLC0415
                mods["TicketManager"] = TicketManager
            except Exception as e:  # noqa: BLE001
                mods["_ticket_err"] = f"{type(e).__name__}: {e}"
            try:
                import yaml  # noqa: PLC0415
                mods["yaml"] = yaml
            except Exception as e:  # noqa: BLE001
                mods["_yaml_err"] = f"{type(e).__name__}: {e}"
            _loaded.update(done=True, err="", mods=mods)
        except Exception as e:  # noqa: BLE001
            _loaded.update(done=True, err=f"{type(e).__name__}: {e}", mods={})
        finally:
            os.chdir(cwd)
        return _loaded


def _ollama_alive(base=None):
    """探一下 ollama 在不在。返回 (ok, msg)。"""
    import urllib.error  # noqa: PLC0415
    import urllib.request  # noqa: PLC0415
    base = (base or OLLAMA_BASE).rstrip("/")
    try:
        with urllib.request.urlopen(f"{base}/api/tags", timeout=2.0) as r:
            return True, ""
    except urllib.error.URLError as e:
        return False, f"连不上 {base}：{e.reason}"
    except Exception as e:  # noqa: BLE001
        return False, f"{type(e).__name__}: {e}"


def _ollama_models(base=None):
    """列出已下载的模型名。空列表表示装好了但没拉模型。"""
    import json as _json  # noqa: PLC0415
    import urllib.request  # noqa: PLC0415
    base = (base or OLLAMA_BASE).rstrip("/")
    try:
        with urllib.request.urlopen(f"{base}/api/tags", timeout=3.0) as r:
            d = _json.loads(r.read().decode("utf-8"))
        return [m.get("name") for m in (d.get("models") or []) if m.get("name")]
    except Exception:  # noqa: BLE001
        return []


def _ollama_chat(prompt, system=None, timeout=60.0, num_predict=120):
    """调 ollama。返回 (ok, text, src)。默认走**原生 /api/chat**。

    ★★ 2026-12-11 实测出的三条硬结论，别再试错 ★★

    1. **必须 `think: False`**。qwen3.5 的 chat template 只有 `{{ .Prompt }}`
       （裸模板），默认会把整段生成塞进 `message.thinking`，
       `message.content` 一直是空字符串。**看 content 为空就以为"模型坏了"
       是最容易犯的错** —— 其实内容在 thinking 里。
    2. **光有 think:False 还不够，提示词末尾要带 `/no_think`**。
       实测：只传 think:False → 300 token 全是思考、content 空；
       加上 `/no_think` → 0.4 s、11 token、content 正常。
    3. **token 上限别给太小**。思考一旦开始，40 token 根本不够它想完，
       会以 `done_reason=length` 收尾且 content 永远为空。

    为什么用 /api/chat 而不是 /v1/chat/completions：
      原生接口能直接看到 `message.thinking`，排查时一眼就能分清
      "没生出来"还是"生到 thinking 里去了"。OpenAI 兼容层看不到这个字段。
    """
    import json as _json  # noqa: PLC0415
    import urllib.error  # noqa: PLC0415
    import urllib.request  # noqa: PLC0415
    base = OLLAMA_BASE.rstrip("/")
    model = OLLAMA_MODEL or (lambda ms: ms[0] if ms else "")(_ollama_models(base))
    if not model:
        return False, "", "ollama 里没有任何模型（先 ollama pull qwen2.5:3b）"
    msgs = []
    if system:
        msgs.append({"role": "system", "content": system})
    msgs.append({"role": "user", "content": prompt})
    payload = {"model": model, "messages": msgs, "stream": False,
               "think": False,
               # ★ -1 = 永不卸载，模型常驻显存。
               #   每次请求都带：ollama 允许单次请求覆盖 keep_alive，
               #   漏带一次就可能被按环境默认值回收，现场表现为
               #   "隔一会儿第一句话又要等 10 秒"。
               "keep_alive": -1,
               "options": {"num_predict": num_predict, "temperature": 0.2}}
    req = urllib.request.Request(f"{base}/api/chat",
                                 data=_json.dumps(payload).encode("utf-8"),
                                 headers={"Content-Type": "application/json"},
                                 method="POST")
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            d = _json.loads(r.read().decode("utf-8"))
    except urllib.error.HTTPError as e:
        body = ""
        try:
            body = e.read().decode("utf-8", "replace")[:120]
        except Exception:  # noqa: BLE001
            pass
        return False, "", f"HTTP {e.code} {body}"
    except Exception as e:  # noqa: BLE001
        return False, "", f"{type(e).__name__}: {e}"

    msg = d.get("message") or {}
    txt = (msg.get("content") or "").strip()
    think = (msg.get("thinking") or "")
    if not txt and think:
        # ★ 思考里有时最后一句就是答案；但绝不把整段思考当记忆点。
        #   只取最后一行，且限制长度，宁可兜底也不印一串英文思考过程。
        tail = [ln.strip() for ln in think.splitlines() if ln.strip()]
        tail = [ln for ln in tail if not ln.lower().startswith(("thinking", "1.", "2."))]
        if tail and len(tail[-1]) <= 30:
            txt = tail[-1]
    if not txt:
        return False, "", (f"content 为空（thinking {len(think)} 字，"
                           f"done_reason={d.get('done_reason')}）")
    return True, txt, model


class ShiqianKit:
    """接待软件用的时迁能力包。所有方法都不会抛异常。"""

    def __init__(self):
        self._tickets = None
        self._router = None
        self._vault = None
        self._cfg = {}
        self._init_err = []
        self._init()

    # ---------------- 初始化 ----------------
    def _init(self):
        st = _ensure_importable()
        mods = st["mods"]
        if st["err"]:
            self._init_err.append(st["err"])
            return
        for k in ("_vault_err", "_llm_err", "_ticket_err", "_yaml_err"):
            if mods.get(k):
                self._init_err.append(f"{k[1:]}: {mods[k]}")

        # 读 config.yaml（含 ollama 地址、码池路径、打印机配置）
        cfg = {}
        yaml = mods.get("yaml")
        if yaml is not None:
            try:
                with open(os.path.join(SHIQIAN, "config.yaml"), "r", encoding="utf-8") as f:
                    cfg = yaml.safe_load(f) or {}
            except Exception as e:  # noqa: BLE001
                self._init_err.append(f"config.yaml 读不了：{type(e).__name__}: {e}")
        self._cfg = cfg

        # 保险箱（云端 Key 在这里，没有也能跑本地 ollama）
        Vault = mods.get("SecurityVault")
        if Vault is not None:
            try:
                self._vault = Vault(os.path.join(SHIQIAN, "data"))
            except Exception as e:  # noqa: BLE001
                self._init_err.append(f"保险箱打不开：{type(e).__name__}: {e}")

        # 大模型路由
        Router = mods.get("DualLLMRouter")
        if Router is not None and self._vault is not None:
            try:
                llm_cfg = cfg.get("llm") or {}
                self._router = Router(self._vault,
                                      mode=llm_cfg.get("mode", "auto"))
            except Exception as e:  # noqa: BLE001
                self._init_err.append(f"LLM 路由建不起来：{type(e).__name__}: {e}")

        # 小票（★ 必须 chdir，TicketManager 用相对 data/ 路径）
        TM = mods.get("TicketManager")
        if TM is not None:
            cwd = os.getcwd()
            try:
                os.chdir(SHIQIAN)
                os.makedirs("data", exist_ok=True)
                self._tickets = TM(cfg.get("ticket") or {}, cfg.get("printer") or {})
            except Exception as e:  # noqa: BLE001
                self._init_err.append(f"小票模块起不来：{type(e).__name__}: {e}")
            finally:
                os.chdir(cwd)

    # ---------------- 健康 ----------------
    def health(self):
        """返回各项能力状态，给界面显示用。"""
        # --- 大模型：先看 ollama（不依赖 cryptography），再看 DualLLMRouter ---
        alive, why = _ollama_alive()
        models = _ollama_models() if alive else []
        if alive and models:
            llm = {"ok": True, "local": True, "local_base": OLLAMA_BASE,
                   "model": OLLAMA_MODEL or models[0], "models": models[:6],
                   "cloud": False, "msg": f"ollama 就绪（{len(models)} 个模型）",
                   "route": "ollama"}
        elif alive and not models:
            llm = {"ok": False, "local": True, "local_base": OLLAMA_BASE,
                   "model": "", "models": [], "cloud": False,
                   "msg": "ollama 在运行，但一个模型都没有（ollama pull qwen2.5:3b）",
                   "route": "ollama"}
        elif self._router is not None:
            try:
                h = self._router.health() or {}
                llm = {"ok": bool(h.get("local_alive") or h.get("cloud_ready")),
                       "local": h.get("local_alive"), "models": [],
                       "local_base": h.get("local_base_url"),
                       "cloud": h.get("cloud_ready"),
                       "msg": h.get("note") or "", "route": "router"}
            except Exception as e:  # noqa: BLE001
                llm = {"ok": False, "msg": f"{type(e).__name__}: {e}", "route": "none"}
        else:
            llm = {"ok": False, "local": False, "models": [], "cloud": False,
                   "msg": f"ollama 未运行（{why}）", "route": "none"}

        # --- 小票 ---
        tk = {"ok": False, "msg": "未载入"}
        if self._tickets is not None:
            cwd = os.getcwd()
            try:
                os.chdir(SHIQIAN)
                ps = self._tickets.pool_status() or {}
                tk = {"ok": True, "remaining": ps.get("unused"),
                      "total": ps.get("total"), "msg": ""}
            except Exception as e:  # noqa: BLE001
                tk = {"ok": False, "msg": f"{type(e).__name__}: {e}"}
            finally:
                os.chdir(cwd)

        # ★ cryptography 缺失只是"云端通道用不了"，不是整体失败：
        #   本地 ollama 通道完全不需要它。所以这类错误降级成 note，不算 error。
        hard = [e for e in self._init_err if "cryptography" not in e]
        soft = [e for e in self._init_err if "cryptography" in e]
        return {"llm": llm, "ticket": tk,
                "errors": hard, "notes": soft,
                "dir": SHIQIAN,
                "ok": (not hard) and bool(llm["ok"] or tk["ok"])}

    # ---------------- 大模型 ----------------
    def remember(self, text, timeout_note=""):
        """让大模型把一句话提炼成 8~15 字记忆点 + 选一个动作。

        返回 {"ok":bool, "memory":str, "action_id":str, "source":str, "msg":str}
        ★ 失败一定要给一个**能用的兜底**：拿原话截断当记忆点。
          小票上不能是空白，否则核销台没法对。
        """
        if not text:
            return {"ok": False, "memory": "", "action_id": "A",
                    "source": "none", "msg": "没有输入"}

        # ① 优先 ollama（零依赖，本地即可用）
        alive, why = _ollama_alive()
        if alive and _ollama_models():
            ok, txt, src = _ollama_chat(MEM_PROMPT + str(text))
            if ok and txt:
                mem = txt.strip().strip('“”"\'。 \n')
                mem = mem.splitlines()[0][:15] if mem else ""
                if mem:
                    return {"ok": True, "memory": mem, "action_id": "A",
                            "source": f"ollama:{src}", "msg": ""}
            why = src if not ok else "模型返回空"

        # ② 退回 DualLLMRouter（有 cryptography 时才有）
        if self._router is not None:
            try:
                r = self._router.infer(str(text)) or {}
                mem = (r.get("memory") or "").strip()
                if mem:
                    return {"ok": True, "memory": mem,
                            "action_id": (r.get("action_id") or "A"),
                            "source": r.get("source") or "router", "msg": ""}
            except Exception as e:  # noqa: BLE001
                why = f"{type(e).__name__}: {e}"

        # ③ 兜底：原话截断。★ 必须给，否则小票上没有记忆点，核销台没法对
        return {"ok": False, "memory": str(text)[:15], "action_id": "A",
                "source": "fallback", "msg": f"大模型不可用（{why}），用原话截断"}

    # ---------------- 小票 ----------------
    def issue(self, memory, action_id="A", action_name=""):
        """发一张小票。返回 {"ok":bool, "ticket":dict|None, "msg":str}"""
        if self._tickets is None:
            return {"ok": False, "ticket": None,
                    "msg": "小票模块未载入：" + ("；".join(self._init_err) or "未知")}
        cwd = os.getcwd()
        try:
            os.chdir(SHIQIAN)
            t = self._tickets.issue_ticket(memory, memory, action_id, action_name)
            return {"ok": True, "ticket": t, "msg": f"小票 #{t.get('ticket_no')}"}
        except Exception as e:  # noqa: BLE001
            return {"ok": False, "ticket": None,
                    "msg": f"{type(e).__name__}: {e}"}
        finally:
            os.chdir(cwd)

    def remember_and_issue(self, text, action_id=None):
        """★ 主入口：一句话 → 记忆点 → 小票。"""
        r = self.remember(text)
        aid = action_id or r.get("action_id") or "A"
        t = self.issue(r["memory"], aid)
        return {"ok": t["ok"], "memory": r["memory"], "action_id": aid,
                "source": r.get("source"), "ticket": t.get("ticket"),
                "msg": t["msg"] if t["ok"] else f"{r.get('msg')}｜{t['msg']}",
                "llm_msg": r.get("msg", "")}