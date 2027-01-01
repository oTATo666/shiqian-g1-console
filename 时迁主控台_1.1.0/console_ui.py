import os
import sys
import time
import json
import hmac
import socket
import ipaddress
import re
import shutil
import subprocess
import threading
from concurrent.futures import ThreadPoolExecutor, wait as _futures_wait
import csv
import wave
from collections import deque
from datetime import datetime

import yaml
import requests
from flask import Flask, render_template, jsonify, request, send_file, Response

app = Flask(__name__)
app.config["TEMPLATES_AUTO_RELOAD"] = True

# 访问机器人（192.168.123.x）时绝不能被系统代理接管：
# 本机挂着 Clash 之类的代理时，requests 默认会走 HTTP_PROXY，
# 结果是"机器人在线但主控台显示离线"。这里统一用不读环境变量的会话。
LOCAL = requests.Session()
LOCAL.trust_env = False

CONFIG_FILE = "config.yaml"
BACKUP_FILE = "config.yaml.bak"
CODES_FILE = "codes.csv"
# 后端业务工程目录：直接复用现有工程里的代码文件，不重复搬运
BACKEND_DIR = os.environ.get(
    "SHIQIAN_BACKEND_DIR",
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "shiqian_v9"),
)

# 启动后多久确认子进程是否还活着（秒）
START_CHECK_DELAY = 1.5
# 日志环形缓冲上限：只保留最近这么多行，避免长时间运行把内存吃满
LOG_MAX = 500
# 启动检查窗口内先攒着输出的上限（每个模块）
EARLY_OUT_MAX = 200

# 全局子进程管理字典
processes = {
    "asr": None,      # main.py
    "redeem": None,   # web_redeem_server.py
    "mock": None,     # mock_robot_server.py
    "sensor": None,   # sensor_bridge.py（必须用 conda g1 的 python 跑）
    "motion": None,   # motion_bridge.py（同样要 conda g1：要 numpy + DDS）
    "vision": None    # vision_bridge.py（conda g1：OpenCV + 人脸/人形检测）
}

# 每个模块的运行状态：stopped / starting / running / failed / missing
module_state = {
    key: {"state": "stopped", "exit_code": None, "msg": "", "started_at": None, "checked": False}
    for key in processes
}

# 启动检查窗口内暂存的输出（1.5 秒后再决定是"补写进日志"还是"当作失败现场整段贴出"）
early_output = {key: deque(maxlen=EARLY_OUT_MAX) for key in processes}

logs_buffer = deque(maxlen=LOG_MAX)
logs_lock = threading.Lock()
state_lock = threading.RLock()

def add_log(message):
    timestamp = time.strftime("%Y-%m-%d %H:%M:%S")
    log_entry = f"[{timestamp}] {message}"
    with logs_lock:
        logs_buffer.append(log_entry)


# ======================================================================
# 密钥处理：密钥不落 config.yaml，接口也不回显
# ----------------------------------------------------------------------
#  存哪：① 系统凭据库（keyring → Windows 凭据管理器）
#        ② 没有 keyring 就用 Windows DPAPI 加密到 data/.secrets.dpapi
#        ③ 两样都没有（非 Windows 且无 keyring）就只认环境变量，拒绝落盘
#  读哪：环境变量 → 系统凭据库 → DPAPI 文件 → 老 config.yaml 里的遗留明文
#  给谁看：GET /api/config 只给 "********"，连长度都不透露
#  没改动：提交上来还是掩码，就当"这格没动"，保留原值；只有清空才算删除
# ======================================================================
SECRET_FIELDS = {
    ("g1", "apikey"): ("SHIQIAN_G1_APIKEY", "G1 机器人接口密钥"),
    ("llm", "apikey"): ("SHIQIAN_LLM_APIKEY", "大模型 API Key"),
    ("redeem", "adminpassword"): ("SHIQIAN_REDEEM_ADMINPASSWORD", "核销后台口令"),
}
SECRET_MASK = "********"
KEYRING_SERVICE = "shiqian_console"
DPAPI_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data", ".secrets.dpapi")

# 老版本 config.yaml 里遗留的明文，只在内存里当兜底用，不参与任何输出
_legacy_secrets = {}
_keyring_mod = None
_keyring_ready = False


def _keyring():
    """拿系统凭据库；拿不到就返回 None（不抛异常，不影响主流程）。"""
    global _keyring_mod, _keyring_ready
    if not _keyring_ready:
        _keyring_ready = True
        try:
            import keyring
            keyring.get_keyring()          # 后端不可用时这一行会抛异常
            _keyring_mod = keyring
        except Exception:
            _keyring_mod = None
    return _keyring_mod


def _dpapi(encrypt, data):
    """
    Windows DPAPI：加密后的密文只有当前 Windows 用户能解开。
    非 Windows 或调用失败返回 None，由调用方决定怎么降级。
    """
    if os.name != "nt":
        return None
    try:
        import ctypes
        from ctypes import wintypes

        class _Blob(ctypes.Structure):
            _fields_ = [("cbData", wintypes.DWORD),
                        ("pbData", ctypes.POINTER(ctypes.c_char))]

        buf = ctypes.create_string_buffer(data, len(data))
        blob_in = _Blob(len(data), ctypes.cast(buf, ctypes.POINTER(ctypes.c_char)))
        blob_out = _Blob()
        crypt32 = ctypes.windll.crypt32
        if encrypt:
            ok = crypt32.CryptProtectData(ctypes.byref(blob_in), "shiqian", None,
                                          None, None, 0, ctypes.byref(blob_out))
        else:
            ok = crypt32.CryptUnprotectData(ctypes.byref(blob_in), None, None,
                                            None, None, 0, ctypes.byref(blob_out))
        if not ok:
            return None
        try:
            return ctypes.string_at(blob_out.pbData, blob_out.cbData)
        finally:
            ctypes.windll.kernel32.LocalFree(blob_out.pbData)
    except Exception:
        return None


def _dpapi_read():
    try:
        with open(DPAPI_FILE, "rb") as f:
            raw = f.read()
    except OSError:
        return {}
    plain = _dpapi(False, raw)
    if not plain:
        return {}
    try:
        store = json.loads(plain.decode("utf-8"))
        return store if isinstance(store, dict) else {}
    except Exception:
        return {}


def _dpapi_write(store):
    blob = _dpapi(True, json.dumps(store, ensure_ascii=False).encode("utf-8"))
    if not blob:
        return False
    try:
        os.makedirs(os.path.dirname(DPAPI_FILE), exist_ok=True)
        tmp = DPAPI_FILE + ".tmp"
        with open(tmp, "wb") as f:
            f.write(blob)
        os.replace(tmp, DPAPI_FILE)
        return True
    except OSError:
        return False


def _secret_key(section, field):
    return f"{section}.{field}"


def secret_backend():
    """当前密钥存在哪一层（只报位置，不含任何值）。"""
    if _keyring() is not None:
        return "keyring"
    if os.name == "nt":
        return "dpapi"
    return "env"


def _store_hint():
    if secret_backend() == "env":
        return ("本机既没有 keyring 也没有 Windows 凭据库，为避免明文落盘已拒绝保存；"
                "请改用环境变量后重启主控台")
    return "系统凭据库写入失败，请检查当前账户权限"


def set_secret(section, field, value):
    """写密钥。返回 False 表示没存成——绝不回退去写 config.yaml。"""
    name = _secret_key(section, field)
    kr = _keyring()
    if kr is not None:
        try:
            kr.set_password(KEYRING_SERVICE, name, value)
            _legacy_secrets.pop(name, None)
            return True
        except Exception:
            pass
    if os.name == "nt":
        store = _dpapi_read()
        store[name] = value
        if _dpapi_write(store):
            _legacy_secrets.pop(name, None)
            return True
    return False


def delete_secret(section, field):
    name = _secret_key(section, field)
    kr = _keyring()
    if kr is not None:
        try:
            kr.delete_password(KEYRING_SERVICE, name)
        except Exception:
            pass
    if os.name == "nt":
        store = _dpapi_read()
        if store.pop(name, None) is not None:
            _dpapi_write(store)
    _legacy_secrets.pop(name, None)


def get_secret(section, field):
    """取真值：环境变量 → 系统凭据库 → DPAPI 文件 → 老配置遗留。"""
    name = _secret_key(section, field)
    env_name = SECRET_FIELDS[(section, field)][0]
    val = os.environ.get(env_name)
    if val:
        return val
    kr = _keyring()
    if kr is not None:
        try:
            val = kr.get_password(KEYRING_SERVICE, name)
        except Exception:
            val = None
        if val:
            return val
    if os.name == "nt":
        val = _dpapi_read().get(name)
        if val:
            return val
    return _legacy_secrets.get(name, "") or ""


def secret_status():
    """只告诉界面"配没配"，不回显任何字符。"""
    return {
        "backend": secret_backend(),
        "configured": {_secret_key(s, f): bool(get_secret(s, f)) for (s, f) in SECRET_FIELDS},
    }


def redact_config(cfg):
    """给前端的副本：密钥位只放掩码或空串。"""
    out = {}
    for section, value in (cfg or {}).items():
        out[section] = dict(value) if isinstance(value, dict) else value
    for (section, field) in SECRET_FIELDS:
        if not isinstance(out.get(section), dict):
            out[section] = {}
        out[section][field] = SECRET_MASK if get_secret(section, field) else ""
    return out


def _default_config():
    """默认配置里没有密钥字段——密钥压根不属于这个文件。"""
    return {
        "g1": {
            "roboturl": "http://192.168.1.100:8080",
            "wsurl": "ws://192.168.1.100:8081",
            "actionendpoint": "/triggeraction/{actionid}",
            "actionstatusendpoint": "/actionstatus/{requestid}"
        },
        "server": {
            "consoleport": 5000,
            "redeemport": 5001,
            "mock_port": 8080,
            "bind_host": "127.0.0.1",
        },
        "promise_bridge": {
            "enabled": True,
            "url": "http://127.0.0.1:7100",
            "ui_path": "/dev",
            "mobile_path": "/mobile",
            "token_env": "SHIQIAN_BRIDGE_TOKEN",
            "promise_auth_header": "",
            "bind_host": "127.0.0.1",
            "allow_tailscale": True,
        },
        "llm": {
            "apiurl": "",
            "model": ""
        },
        "redeem": {
            "logenabled": True
        },
        "behavior": {
            "actioncooldownsec": 2,
            "requestttlsec": 60,
            "callbacktimeoutsec": 5,
            "tts_volume": 80
        },
        # 首次见面：视觉桥（OpenCV 人脸/人形）+ Livox MID360
        "vision": {
            "enabled": True,
            "host": "127.0.0.1",
            "port": 5013,
            "stream": "http://192.168.123.164:8081/stream",
            "present_on": 2.0,
            "present_off": 4.0,
            "greet": True,
            "greet_text": "你好呀，第一次见。我是时迁。",
            "autostart": True
        },
        "lidar": {"ip": "192.168.123.120"},
        # 语音主程序（子进程）接收文字的口子：主控台在这里投喂文本，
        # 替代"对着黑窗口敲键盘"这条在托管模式下根本不存在的路径
        "worker": {
            "host": "127.0.0.1",
            "port": 5010
        },
        # G1 传感器桥：单独一个进程（Python 3.10 + unitree_sdk2py），
        # 主控台只做代理。python 留空则自动找 conda g1 环境。
        "sensor": {
            "enabled": True,
            "host": "127.0.0.1",
            "port": 5011,
            "python": "",
            "ifaceaddr": "",
            "ifacename": "",
            "motorcount": 29,
            "videourl": "",
            "robotip": "192.168.123.161"
        }
    }


def _write_config_file(data):
    with open(CONFIG_FILE, "w", encoding="utf-8") as f:
        yaml.safe_dump(data, f, allow_unicode=True)


def _absorb_and_strip(config):
    """把配置里残留的明文密钥挪进凭据库，并保证返回的字典里没有密钥。"""
    if not isinstance(config, dict):
        return {}
    moved = []
    stripped = False
    for (section, field) in SECRET_FIELDS:
        sect = config.get(section)
        if not isinstance(sect, dict):
            continue
        if field not in sect:
            continue
        raw = sect.pop(field)                # 先摘下来，后面绝不写回文件
        stripped = True
        if not raw:
            continue
        raw = str(raw).strip()
        if not raw or raw == SECRET_MASK:
            continue
        name = _secret_key(section, field)
        _legacy_secrets[name] = raw          # 先兜底，保证本次运行取得到
        if set_secret(section, field, raw):
            moved.append(name)
        else:
            add_log(f"[配置] {SECRET_FIELDS[(section, field)][1]} 暂时仍留在 config.yaml 里：{_store_hint()}")
    if stripped:
        # 只要文件里出现过密钥字段（哪怕是空的），就回写一次把它彻底删掉；
        # 回写后文件里不再有这些键，之后每次都走不到这里。
        try:
            _write_config_file(config)
            if moved:
                add_log(f"[配置] 已把 config.yaml 里 {len(moved)} 项明文密钥移入{secret_backend()}，文件中不再保留")
            else:
                add_log("[配置] 已从 config.yaml 中移除空的密钥字段")
        except OSError:
            add_log("[配置] 密钥字段已从内存配置中摘除，但回写 config.yaml 失败")
    return config


def load_config():
    """读配置：返回的字典里永远没有密钥，密钥要用 get_secret() 单独取。"""
    if not os.path.exists(CONFIG_FILE):
        _write_config_file(_default_config())
    try:
        with open(CONFIG_FILE, "r", encoding="utf-8") as f:
            raw = yaml.safe_load(f) or {}
    except Exception as e:
        add_log(f"[配置] 读取失败（{type(e).__name__}），本轮改用默认配置")
        raw = _default_config()
    return _absorb_and_strip(raw)


def save_config(data):
    """
    存配置。密钥单独进凭据库，config.yaml 只写普通参数。
    返回未能保存的项（空列表表示全部成功）。
    """
    cfg = dict(data or {})
    problems = []
    for (section, field), (env_name, label) in SECRET_FIELDS.items():
        sect = cfg.get(section)
        if not isinstance(sect, dict):
            continue
        incoming = sect.pop(field, None)     # 无论什么情况都不让它落盘
        if incoming is None:
            continue                         # 这次没提交这一格，保留原值
        incoming = str(incoming).strip()
        if incoming == SECRET_MASK:
            continue                         # 界面显示掩码 = 用户没动这一格
        if incoming == "":
            delete_secret(section, field)    # 清空才算删除
            add_log(f"[配置] 已清除{label}")
            continue
        if set_secret(section, field, incoming):
            add_log(f"[配置] 已更新{label}（存入{secret_backend()}，不写配置文件）")
        else:
            problems.append(f"{label}未保存：{_store_hint()}")
    if os.path.exists(CONFIG_FILE):
        shutil.copy(CONFIG_FILE, BACKUP_FILE)

    # 页面只提交固定的几个段，其余段（skills / avatar 等）要原样保留，
    # 否则点一次保存就把没在表单里的配置整段冲掉。
    old = {}
    if os.path.exists(CONFIG_FILE):
        try:
            with open(CONFIG_FILE, "r", encoding="utf-8") as f:
                old = yaml.safe_load(f) or {}
        except Exception:
            old = {}
    if isinstance(old, dict):
        for section, value in old.items():
            # 老文件里若还有遗留明文密钥，绝不借这次合并写回去
            if isinstance(value, dict):
                for (sec, fld) in SECRET_FIELDS:
                    if sec == section:
                        value.pop(fld, None)
            if section not in cfg:
                cfg[section] = value
            elif isinstance(value, dict) and isinstance(cfg.get(section), dict):
                for k, v in value.items():
                    cfg[section].setdefault(k, v)   # 只补缺，不覆盖用户这次改的值

    # 防止 promise_bridge 误传入任何明文 token/secret 落盘
    pb = cfg.get("promise_bridge")
    if isinstance(pb, dict):
        for forbidden_key in ("token", "secret", "apikey", "password", "credential"):
            pb.pop(forbidden_key, None)
        t_env = str(pb.get("token_env") or "SHIQIAN_BRIDGE_TOKEN").strip()
        if not re.match(r"^[A-Za-z_][A-Za-z0-9_]{1,63}$", t_env):
            problems.append("promise_bridge.token_env 必须是合法的环境变量名（如 SHIQIAN_BRIDGE_TOKEN）")
            t_env = "SHIQIAN_BRIDGE_TOKEN"
        pb["token_env"] = t_env
        raw_url = str(pb.get("url") or "http://127.0.0.1:7100").strip().rstrip("/")
        if "@" in raw_url:
            problems.append("Promise 地址中禁止内嵌账号或密码，请仅通过环境变量配置密钥")
            raw_url = "http://127.0.0.1:7100"
        pb["url"] = raw_url or "http://127.0.0.1:7100"
        b_host = str(pb.get("bind_host") or "127.0.0.1").strip()
        ok_host, norm_host, host_err = _validate_bind_host(b_host, bool(pb.get("allow_tailscale", True)))
        if not ok_host:
            problems.append(host_err)
        else:
            pb["bind_host"] = norm_host

    _write_config_file(cfg)
    _sensor_py_cache["checked"] = False
    _sensor_py_cache["ts"] = 0.0
    add_log("系统配置已更新并自动备份")
    return problems

@app.route("/")
def index():
    return render_template("console.html")


# ======================================================================
# 虚拟形象与开机画面配置 / 资源上传 API
# ======================================================================
AVATAR_ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "static", "avatars")
_AVATAR_SLOTS = {
    "boot": ("boot.mp4", (".mp4", ".webm")),
    "hero": ("hero.png", (".png", ".jpg", ".jpeg", ".webp")),
    "icon": ("icon.png", (".png", ".jpg", ".jpeg", ".webp")),
    "greet": ("greet.jpg", (".png", ".jpg", ".jpeg", ".webp")),
}


def _avatar_cfg():
    cfg = load_config()
    av = dict(cfg.get("avatar") or {})
    av.setdefault("enabled", True)
    av.setdefault("active_pack", "shiqian_sakura")
    av.setdefault("boot_enabled", True)
    av.setdefault("boot_duration_ms", 4200)
    av.setdefault("allow_skip", True)
    av.setdefault("name", "时迁")
    av.setdefault("theme", "sakura_sage")
    return av


def _avatar_pack_urls(pack_name):
    safe = "".join(c for c in str(pack_name or "shiqian_sakura") if c.isalnum() or c in ("_", "-")) or "shiqian_sakura"
    pdir = os.path.join(AVATAR_ROOT, safe)
    urls = {"pack": safe, "boot_url": "", "hero_url": "/static/shiqian.png",
            "icon_url": "/static/shiqian.png", "greet_url": ""}
    if os.path.isdir(pdir):
        for slot, (fname, _) in _AVATAR_SLOTS.items():
            fpath = os.path.join(pdir, fname)
            if os.path.exists(fpath):
                ts = int(os.path.getmtime(fpath))
                urls[f"{slot}_url"] = f"/static/avatars/{safe}/{fname}?v={ts}"
    return urls


@app.route("/api/avatar/info", methods=["GET"])
def api_avatar_info():
    av = _avatar_cfg()
    packs = []
    if os.path.isdir(AVATAR_ROOT):
        for name in sorted(os.listdir(AVATAR_ROOT)):
            if os.path.isdir(os.path.join(AVATAR_ROOT, name)):
                packs.append(name)
    urls = _avatar_pack_urls(av.get("active_pack"))
    return jsonify({
        "ok": True,
        "data": {
            "config": av,
            "packs": packs,
            "assets": urls,
        },
        "msg": "ok",
    })


@app.route("/api/avatar/upload", methods=["POST"])
def api_avatar_upload():
    slot = (request.args.get("slot") or "").strip().lower()
    if slot not in _AVATAR_SLOTS:
        return jsonify({"ok": False, "msg": "未知素材槽位（仅支持 boot / hero / icon / greet）"}), 400
    f = request.files.get("file")
    if not f or not f.filename:
        return jsonify({"ok": False, "msg": "未收到上传文件"}), 400
    target_name, allowed_exts = _AVATAR_SLOTS[slot]
    ext = os.path.splitext(f.filename)[1].lower()
    if ext not in allowed_exts:
        return jsonify({"ok": False, "msg": f"格式不支持，请上传 {', '.join(allowed_exts)}"}), 400
    raw = f.read()
    if not raw:
        return jsonify({"ok": False, "msg": "文件内容为空"}), 400
    if len(raw) > 50 * 1024 * 1024:
        return jsonify({"ok": False, "msg": "文件超过 50MB 上限"}), 400
    av = _avatar_cfg()
    pack = (request.args.get("pack") or av.get("active_pack") or "shiqian_sakura").strip()
    safe_pack = "".join(c for c in pack if c.isalnum() or c in ("_", "-")) or "shiqian_sakura"
    pdir = os.path.join(AVATAR_ROOT, safe_pack)
    os.makedirs(pdir, exist_ok=True)
    dst = os.path.join(pdir, target_name)
    with open(dst, "wb") as out:
        out.write(raw)
    add_log(f"[avatar] 已更新形象包 [{safe_pack}] 的 {slot} 素材 ({round(len(raw)/1024, 1)} KB)")
    return jsonify({"ok": True, "data": _avatar_pack_urls(safe_pack), "msg": f"已更新 {slot} 素材"})


@app.route("/api/health", methods=["GET"])
def api_health():
    py_version = sys.version.split()[0]
    req_exists = os.path.exists("requirements.txt")
    codes_exists = os.path.exists(CODES_FILE)
    config_exists = os.path.exists(CONFIG_FILE)
    
    deps_ok = True
    try:
        import yaml, requests
    except ImportError:
        deps_ok = False

    return jsonify({
        "ok": True,
        "data": {
            "python_version": py_version,
            "dependencies_installed": deps_ok,
            "config_exists": config_exists,
            "codes_exists": codes_exists,
            "requirements_exists": req_exists,
            "auth": _auth_public_meta(),
        },
        "msg": "体检正常"
    })

@app.route("/api/install", methods=["POST"])
def api_install():
    try:
        add_log("开始自动安装/更新依赖包...")
        result = subprocess.run([sys.executable, "-m", "pip", "install", "-r", "requirements.txt"], 
                                capture_output=True, text=True, timeout=120)
        if result.returncode == 0:
            add_log("依赖安装成功")
            return jsonify({"ok": True, "data": result.stdout, "msg": "依赖安装成功"})
        else:
            add_log(f"依赖安装失败: {result.stderr}")
            return jsonify({"ok": False, "data": result.stderr, "msg": "依赖安装失败"})
    except Exception as e:
        return jsonify({"ok": False, "data": str(e), "msg": f"安装异常: {str(e)}"})

@app.route("/api/config", methods=["GET", "POST"])
def api_config():
    if request.method == "GET":
        # 只给掩码，绝不原样返回明文密钥
        return jsonify({"ok": True, "data": redact_config(load_config()),
                        "secrets": secret_status(), "msg": "读取配置成功（密钥不回显）"})
    else:
        try:
            new_data = request.json
            if not new_data:
                return jsonify({"ok": False, "msg": "无效的配置数据"})
            problems = save_config(new_data)
            if problems:
                return jsonify({"ok": False, "data": redact_config(load_config()),
                                "secrets": secret_status(), "msg": "；".join(problems)})
            return jsonify({"ok": True, "data": redact_config(load_config()),
                            "secrets": secret_status(), "msg": "配置保存成功"})
        except Exception as e:
            return jsonify({"ok": False, "msg": f"保存失败: {str(e)}"})

@app.route("/api/rollback_config", methods=["POST"])
def api_rollback():
    if os.path.exists(BACKUP_FILE):
        shutil.copy(BACKUP_FILE, CONFIG_FILE)
        add_log("已成功回滚至上一版配置")
        return jsonify({"ok": True, "data": load_config(), "msg": "配置回滚成功"})
    return jsonify({"ok": False, "msg": "没有找到历史备份文件"})

@app.route("/api/status", methods=["GET"])
def api_status():
    status_dict = {}
    for key, proc in processes.items():
        alive = proc is not None and proc.poll() is None
        pid = proc.pid if alive else None
        with state_lock:
            st = dict(module_state[key])
        # 进程已经悄悄死了但状态还没被检查线程更新时，这里兜一下
        if proc is not None and not alive and st["state"] == "running":
            st["state"] = "failed"
            st["exit_code"] = proc.returncode
        status_dict[key] = {
            "alive": alive,
            "pid": pid,
            "state": st["state"],
            "exit_code": st["exit_code"],
            "msg": st["msg"],
            "started_at": st["started_at"],
        }

    cfg = load_config()
    g1_url = cfg.get("g1", {}).get("roboturl", "http://127.0.0.1:8080")
    g1_connected = False
    try:
        res = LOCAL.get(g1_url, timeout=1.2)
        g1_connected = res.status_code < 500
    except Exception:
        g1_connected = False

    # 传感器桥的实时状态：只有 /health 有响应且 DDS 就绪且收到 2 秒内 lowstate 才算 ready
    sensor = {"bridge": False, "health": False, "dds": False, "ready": False,
              "not_ready_reason": "", "hz": 0.0, "lowstate_age_ms": None,
              "mic": False, "video": False, "error": "",
              "python": _sensor_py_cache["path"] or "", "video_note": ""}
    try:
        rh = LOCAL.get(_sensor_base() + "/health", timeout=0.6)
        sensor["health"] = rh.status_code == 200
    except Exception:
        sensor["health"] = False

    try:
        r = LOCAL.get(_sensor_base() + "/state", timeout=0.9)
        j = r.json()
        sensor["bridge"] = True
        sensor["dds"] = bool(j.get("dds", {}).get("ready"))
        link = j.get("link") or {}
        sensor["hz"] = link.get("lowstate_hz") or 0
        age_ms = link.get("lowstate_age_ms")
        sensor["lowstate_age_ms"] = age_ms
        sensor["mic"] = bool((j.get("mic") or {}).get("active"))
        sensor["video"] = bool((j.get("video") or {}).get("has_frame"))
        sensor["video_note"] = (j.get("video") or {}).get("note") or ""
        sensor["error"] = (j.get("dds") or {}).get("error") or ""
        lowstate_ok = (age_ms is not None and age_ms < 2000)
        sensor["ready"] = bool(sensor["health"] and sensor["dds"] and lowstate_ok)
        if not sensor["ready"]:
            if not sensor["health"]:
                sensor["not_ready_reason"] = "健康检查未响应"
            elif not sensor["dds"]:
                sensor["not_ready_reason"] = f"DDS 未绑定（{sensor['error']}）" if sensor["error"] else "DDS 未绑定"
            else:
                sensor["not_ready_reason"] = "无 lowstate 数据"
        if sensor["ready"]:
            g1_connected = True          # DDS 就绪且持续收到 lowstate，比 HTTP 探测更可信
    except Exception:
        sensor["error"] = "传感器桥未响应"
        sensor["not_ready_reason"] = "传感器桥未响应"

    # 桥是外部起的时候没有子进程句柄，但接口通了 —— 按真实就绪状态反映
    if sensor["bridge"] and not status_dict["sensor"]["alive"]:
        status_dict["sensor"].update({
            "alive": True, "pid": None, "state": "running",
            "msg": "外部进程（非主控台托管）",
        })
    status_dict["sensor"]["ready"] = sensor["ready"]
    status_dict["sensor"]["not_ready_reason"] = sensor["not_ready_reason"]
    if status_dict["sensor"]["alive"] and not sensor["ready"]:
        status_dict["sensor"]["state"] = "degraded"
        status_dict["sensor"]["msg"] = f"桥已启动，机器人未就绪：{sensor['not_ready_reason']}"

    # 动作模组桥的实时状态：只有 /health 有响应且 /state.ready 为 True 才算就绪
    motion = {"bridge": False, "health": False, "dds": False, "reachable": False,
              "lowstate_age_s": None, "mode": None, "ready": False,
              "not_ready_reason": "", "error": ""}
    try:
        mh = LOCAL.get(_motion_base() + "/health", timeout=0.6)
        motion["health"] = mh.status_code == 200
    except Exception:
        motion["health"] = False

    try:
        # 动作桥 /state 会顺带 ping 一次机器人并查 MotionSwitcher，0.9 秒
        # 在机器人刚上电时不够，页面会误报“动作桥未响应”。
        mr = LOCAL.get(_motion_base() + "/state", timeout=3.0)
        mj = mr.json()
        motion["bridge"] = True
        dds_info = mj.get("dds") or {}
        motion["dds"] = bool(dds_info.get("ok"))
        motion["reachable"] = bool(mj.get("reachable"))
        motion["lowstate_age_s"] = mj.get("lowstate_age_s")
        motion["mode"] = mj.get("mode")
        motion["fsm"] = mj.get("fsm")
        motion["fsm_name"] = mj.get("fsm_name")
        motion["knee_tau"] = mj.get("knee_tau")
        motion["tilt_deg"] = mj.get("tilt_deg")
        motion["soc"] = mj.get("soc")
        motion["plan_active"] = bool(mj.get("plan_active"))
        motion["ready"] = bool(motion["health"] and mj.get("ready"))
        if not motion["ready"]:
            if not motion["health"]:
                motion["not_ready_reason"] = "健康检查未响应"
            elif not motion["dds"]:
                dds_msg = dds_info.get("msg") or ""
                motion["not_ready_reason"] = f"DDS 未绑定（{dds_msg}）" if dds_msg else "DDS 未绑定"
            elif not motion["reachable"]:
                motion["not_ready_reason"] = "ping 机器人失败"
            else:
                motion["not_ready_reason"] = "无 lowstate 数据"
    except Exception:
        motion["error"] = "动作桥未响应"
        motion["not_ready_reason"] = "动作桥未响应"

    if motion["bridge"] and not status_dict["motion"]["alive"]:
        status_dict["motion"].update({
            "alive": True, "pid": None, "state": "running",
            "msg": "外部进程（非主控台托管）",
        })
    status_dict["motion"]["ready"] = motion["ready"]
    status_dict["motion"]["not_ready_reason"] = motion["not_ready_reason"]
    if status_dict["motion"]["alive"] and not motion["ready"]:
        status_dict["motion"]["state"] = "degraded"
        status_dict["motion"]["msg"] = f"桥已启动，机器人未就绪：{motion['not_ready_reason']}"

    nav5020_up = _reception_nav_alive(timeout=0.6)
    nav5020_pid = (_reception_nav_proc.pid
                   if (_reception_nav_proc is not None and _reception_nav_proc.poll() is None) else None)
    status_dict["nav5020"] = {
        "alive": nav5020_up,
        "pid": nav5020_pid,
        "state": "running" if nav5020_up else "stopped",
        "exit_code": None,
        "msg": ("导航接待台就绪 (:5020)" if nav5020_up else "未运行"),
        "started_at": None,
        "ready": nav5020_up,
    }

    return jsonify({
        "ok": True,
        "data": {
            "modules": status_dict,
            "g1_connected": g1_connected,
            "sensor": sensor,
            "motion": motion,
            "nav5020": {"running": nav5020_up, "port": RECEPTION_NAV_PORT, "url": f"http://127.0.0.1:{RECEPTION_NAV_PORT}/"},
            "promise": _probe_promise_cached(),
        },
        "msg": "获取状态成功"
    })

def _pump_output(key, proc):
    """
    后台线程：持续读子进程 stdout，实时写进环形日志。

    为什么必须要它：Popen 的 stdout 是管道，管道缓冲区满了子进程会阻塞在 write 上，
    再也跑不动 —— 表现出来就是"启动成功但一直没反应"。所以必须有人一直读。
    """
    try:
        for raw in iter(proc.stdout.readline, ""):
            line = raw.rstrip("\r\n")
            with state_lock:
                if not module_state[key]["checked"]:
                    early_output[key].append(line)
                    continue
            add_log(f"[{key}] {line}")
    except Exception as e:                      # 进程被杀时 readline 可能抛异常
        add_log(f"[{key}] 读取输出中断: {type(e).__name__}")
    finally:
        try:
            proc.stdout.close()
        except Exception:
            pass
        # 管道读到 EOF = 进程结束了。启动窗口内退出由 _verify_started 汇报；
        # 这里只负责"跑着跑着自己死了"的情况，否则页面上会一直显示在运行。
        code = proc.poll()
        if code is not None:
            with state_lock:
                st = module_state[key]
                unexpected = st["state"] in ("starting", "running")
                if unexpected:
                    st["state"] = "failed"
                    st["exit_code"] = code
            if unexpected:
                add_log(f"⚠️ 模块 [{key}] 进程已退出（退出码 {code}），"
                        f"模块状态已标记为「启动失败」")


def _verify_started(key, script_name, proc):
    """
    启动后 START_CHECK_DELAY 秒确认一次：还活着就算成功；已经退出就是启动失败，
    把它在窗口内吐出的输出整段贴进日志，而不是只留一个 PID 让人猜。
    """
    time.sleep(START_CHECK_DELAY)
    alive = proc.poll() is None
    with state_lock:
        st = module_state[key]
        st["checked"] = True
        buffered = list(early_output[key])
        early_output[key].clear()
        if alive:
            st["state"] = "running"
        else:
            st["state"] = "failed"
            st["exit_code"] = proc.returncode

    if alive:
        for line in buffered:
            add_log(f"[{key}] {line}")
        add_log(f"模块 [{key}] 运行正常（PID {proc.pid}）")
        return

    code = proc.returncode
    add_log(f"❌ 模块 [{key}] 启动失败：进程在 {START_CHECK_DELAY:.1f} 秒内退出（退出码 {code}）")
    if buffered:
        add_log(f"—— [{key}] 退出前的完整输出（{len(buffered)} 行）——")
        for line in buffered:
            add_log(f"[{key}] {line}")
        add_log(f"—— [{key}] 输出结束 ——")
    else:
        add_log(f"[{key}] 没有任何输出就退出了，常见原因：缺依赖、端口被占用、"
                f"脚本里 if __name__ == '__main__' 逻辑要求交互输入")
    add_log(f"排查建议：cd {BACKEND_DIR} && {sys.executable} {script_name}，手动跑一次看报错")


def start_process(key, script_name, extra_args=None, python=None, extra_env=None):
    """启动一个后端模块并立刻接管它的输出。返回 (ok, msg)。"""
    with state_lock:
        proc = processes.get(key)
        if proc is not None and proc.poll() is None:
            return True, "已在运行"

        script = os.path.join(BACKEND_DIR, script_name)
        if not os.path.exists(script):
            module_state[key].update({"state": "missing", "msg": f"未找到 {script_name}"})
            add_log(f"模块 [{key}] 跳过：未找到 {script_name}（用 SHIQIAN_BACKEND_DIR 指定后端工程）")
            return False, f"未找到 {script_name}"

        cfg = load_config()
        worker = cfg.get("worker", {}) or {}
        env = os.environ.copy()
        env.setdefault("PYTHONIOENCODING", "utf-8")
        env["PYTHONUNBUFFERED"] = "1"            # 不缓冲，日志才算"实时"
        env["SHIQIAN_WORKER_HOST"] = str(worker.get("host", "127.0.0.1"))
        env["SHIQIAN_WORKER_PORT"] = str(worker.get("port", 5010))
        # 明确告诉子进程"你被托管了"。只靠 isatty() 在 Windows 上不可靠：
        # 用 git-bash 或某些启动器时，即使 stdin 是空设备也照样返回 True。
        env["SHIQIAN_MANAGED"] = "1"
        env.setdefault("SHIQIAN_BACKEND_DIR", BACKEND_DIR)
        if extra_env:
            env.update({k: str(v) for k, v in extra_env.items() if v is not None})

        exe = python or sys.executable
        # 便携版 runtime 是 embeddable 包，._pth 会开启隔离模式：
        # 脚本目录不进 sys.path、PYTHONPATH 也被忽略 —— 直接 `python main.py`
        # 必然报 ModuleNotFoundError: modules。所以统一经 _backend_runner 起，
        # 由它把后端目录插进 sys.path[0] 再 runpy 执行。
        runner = os.path.join(os.path.dirname(os.path.abspath(__file__)), "_backend_runner.py")
        if os.path.exists(runner):
            cmd = [exe, "-u", runner, script] + list(extra_args or [])
        else:
            cmd = [exe, "-u", script] + list(extra_args or [])
        try:
            p = subprocess.Popen(
                cmd, cwd=BACKEND_DIR,
                stdin=subprocess.DEVNULL,        # 关键：子进程拿到的是"非 TTY"，才会走托管模式
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, encoding="utf-8", errors="replace", bufsize=1, env=env,
            )
        except Exception as e:
            module_state[key].update({"state": "failed", "msg": str(e)})
            add_log(f"❌ 模块 [{key}] 启动失败: {e}")
            return False, str(e)

        processes[key] = p
        early_output[key].clear()
        module_state[key].update({
            "state": "starting", "exit_code": None, "msg": "",
            "started_at": time.strftime("%Y-%m-%d %H:%M:%S"), "checked": False,
        })

    add_log(f"模块 [{key}] ({script_name}) 已拉起，PID: {p.pid}，{START_CHECK_DELAY:.1f} 秒后确认存活")

    threading.Thread(target=_pump_output, args=(key, p), daemon=True, name=f"pump-{key}").start()
    threading.Thread(target=_verify_started, args=(key, script_name, p), daemon=True, name=f"verify-{key}").start()
    return True, "已启动"


# ======================================================================
# G1 传感器桥（sensor_bridge.py）
# ----------------------------------------------------------------------
#  这里跑不了 DDS：便携版 runtime 是 Python 3.14，没有 cyclonedds / numpy。
#  所以传感器桥必须用 conda g1（Python 3.10）那个解释器单独跑，
#  主控台只负责拉起它、代理它的 HTTP 和 MJPEG。
# ======================================================================
SENSOR_SCRIPT = "sensor_bridge.py"
_sensor_py_cache = {
    "path": None, "checked": False, "ok": False, "msg": "未检测",
    "ts": 0.0, "cfg_py": None,
}
_SENSOR_PY_FAIL_TTL = 10.0


def _sensor_cfg():
    cfg = load_config()
    return cfg.get("sensor", {}) or {}


def _sensor_base():
    s = _sensor_cfg()
    host = str(s.get("host") or "127.0.0.1")
    try:
        port = int(s.get("port") or 5011)
    except (TypeError, ValueError):
        port = 5011
    return f"http://{host}:{port}"


def _join_win_or_os(base, *parts):
    if "\\" in base and os.sep != "\\":
        return base.rstrip("\\/") + "\\" + "\\".join(parts)
    return os.path.join(base, *parts)


def _parent_dir(path, levels=1):
    p = path.rstrip("\\/")
    sep = "\\" if ("\\" in p and os.sep != "\\") else os.sep
    for _ in range(levels):
        idx = p.rfind(sep)
        if idx <= 0:
            return ""
        p = p[:idx]
    return p


def _candidate_pythons():
    """按优先级列出可能的解释器：配置 > 环境变量 > 激活环境 > conda 各环境。"""
    seen, out = set(), []

    def _norm(p):
        return os.path.normcase(p.replace("/", "\\")) if "\\" in p else os.path.normcase(os.path.normpath(p))

    def add(p, require_exists=False):
        p = (p or "").strip()
        if not p:
            return
        if require_exists and not os.path.exists(p):
            return
        key = _norm(p)
        if key not in seen:
            seen.add(key)
            out.append(p)

    # 1. config & explicit env var (keep order)
    add(_sensor_cfg().get("python") or "", require_exists=False)
    add(os.environ.get("SHIQIAN_SENSOR_PYTHON", ""), require_exists=False)

    # 1b. 项目自带的桥接环境：优先于系统 Python / conda。
    #     便携包可以随包带一个 bridge_env（Python 3.10 venv），
    #     这样换电脑时不用再让用户手填 conda 路径。
    pkg_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    for rel in ("bridge_env", "g1_bridge_env"):
        base = os.path.join(pkg_root, rel)
        add(os.path.join(base, "Scripts", "python.exe"), require_exists=True)
        add(os.path.join(base, "python.exe"), require_exists=True)
    # 固定位置的桥接环境（安装脚本默认建在这里，不跟 OneDrive 跑）
    add(os.path.expanduser(r"~\G1_Bridge_Env\Scripts\python.exe"), require_exists=True)
    local_app_dir = os.environ.get("LOCALAPPDATA", "").strip()
    if local_app_dir:
        add(_join_win_or_os(local_app_dir, "Shiqian", "bridge_env", "Scripts", "python.exe"),
            require_exists=True)

    # 2. Active conda env (%CONDA_PREFIX%\python.exe)
    conda_prefix = os.environ.get("CONDA_PREFIX", "").strip()
    if conda_prefix:
        add(_join_win_or_os(conda_prefix, "python.exe"), require_exists=True)

    # 3. CONDA_EXE root (two levels up from Scripts\conda.exe)
    conda_exe = os.environ.get("CONDA_EXE", "").strip()
    roots = []
    seen_roots = set()

    def add_root(r):
        r = (r or "").strip()
        if not r:
            return
        k = _norm(r)
        if k not in seen_roots:
            seen_roots.add(k)
            roots.append(r)

    if conda_exe:
        exe_root = _parent_dir(conda_exe, 2)
        if exe_root:
            add_root(exe_root)

    # 4. Output of `conda env list --json` via CONDA_EXE or conda on PATH
    conda_bin = conda_exe or shutil.which("conda")
    if conda_bin:
        try:
            r = subprocess.run(
                [conda_bin, "env", "list", "--json"],
                capture_output=True, text=True, timeout=8,
            )
            if r.returncode == 0 and r.stdout:
                data = json.loads(r.stdout)
                envs_list = data.get("envs") or []
                envs_sorted = sorted(
                    envs_list,
                    key=lambda e: (os.path.basename(str(e).rstrip("\\/")) != "g1", str(e)),
                )
                for env_dir in envs_sorted:
                    add(_join_win_or_os(str(env_dir), "python.exe"), require_exists=True)
        except Exception:
            pass

    # 5. Standard & multi-drive conda roots
    for r in (
        os.path.expanduser(r"~\miniconda3"),
        os.path.expanduser(r"~\anaconda3"),
        os.path.expanduser(r"~\miniforge3"),
        os.path.expanduser(r"~\mambaforge"),
        os.path.expanduser(r"~\micromamba"),
    ):
        add_root(r)

    local_app = os.environ.get("LOCALAPPDATA", "").strip()
    if local_app:
        add_root(_join_win_or_os(local_app, "miniconda3"))
        # 官方 Python 安装器默认装在 %LOCALAPPDATA%\Programs\Python\Python3xx。
        # 以前这里只找 conda，导致“明明装了 Python 3.10 也报无候选路径”。
        py_root = _join_win_or_os(local_app, "Programs", "Python")
        if os.path.isdir(py_root):
            try:
                py_names = sorted(os.listdir(py_root), key=lambda n: (n.lower() != "python310", n))
            except OSError:
                py_names = []
            for name in py_names:
                if name.lower().startswith("python3"):
                    add(_join_win_or_os(py_root, name, "python.exe"), require_exists=True)
        add(_join_win_or_os(local_app, "Programs", "Python", "Python310", "python.exe"),
            require_exists=True)

    add_root(r"C:\ProgramData\miniconda3")
    add_root(r"C:\ProgramData\Anaconda3")
    add(r"C:\Python310\python.exe", require_exists=True)
    add(r"C:\Program Files\Python310\python.exe", require_exists=True)

    for letter in "ABCDEFGHIJKLMNOPQRSTUVWXYZ":
        drive = f"{letter}:\\"
        if os.path.exists(drive):
            for folder in ("miniconda3", "anaconda3", "miniforge3", "Anaconda3"):
                add_root(f"{drive}{folder}")

    for root in roots:
        envs_dir = _join_win_or_os(root, "envs")
        if os.path.exists(envs_dir):
            try:
                names = sorted(os.listdir(envs_dir), key=lambda n: (n != "g1", n))
            except OSError:
                names = []
            for name in names:
                add(_join_win_or_os(envs_dir, name, "python.exe"), require_exists=True)
        add(_join_win_or_os(root, "python.exe"), require_exists=True)

    return out


def detect_sensor_python(force=False):
    """
    找一个能 `import unitree_sdk2py, cyclonedds, numpy` 的解释器。
    成功结果持久化缓存；失败结果最多缓存 10 秒；force=True 或配置变更时强制重测。
    """
    cfg_py = (_sensor_cfg().get("python") or "").strip()
    now = time.time()
    if not force and _sensor_py_cache["checked"] and _sensor_py_cache.get("cfg_py") == cfg_py:
        if _sensor_py_cache["ok"]:
            return _sensor_py_cache
        if (now - _sensor_py_cache.get("ts", 0.0)) < _SENSOR_PY_FAIL_TTL:
            return _sensor_py_cache

    candidates = _candidate_pythons()
    tried = []
    first_err = None
    for path in candidates:
        tried.append(path)
        if not os.path.exists(path):
            continue
        try:
            r = subprocess.run(
                [path, "-c", "import unitree_sdk2py, cyclonedds, numpy; print('ok')"],
                capture_output=True, text=True, timeout=25,
            )
            if r.returncode == 0 and "ok" in (r.stdout or ""):
                _sensor_py_cache.update({
                    "path": path, "checked": True, "ok": True,
                    "msg": "unitree_sdk2py / cyclonedds / numpy 可用",
                    "ts": time.time(), "cfg_py": cfg_py,
                })
                return _sensor_py_cache
            err_lines = (r.stderr or r.stdout or "").strip().splitlines()
            err_line = err_lines[-1] if err_lines else f"退出码 {r.returncode}"
            if first_err is None:
                first_err = f"{path}: {err_line}"
        except Exception as e:
            if first_err is None:
                first_err = f"{path}: {type(e).__name__}: {e}"

    tried_str = ", ".join(tried) if tried else "（无候选路径）"
    err_part = f"；首个存在路径报错：{first_err}" if first_err else "；未找到任何存在的 python.exe"
    msg = f"未找到可用 Python（需 unitree_sdk2py, cyclonedds, numpy）。已尝试：{tried_str}{err_part}"
    _sensor_py_cache.update({
        "path": None, "checked": True, "ok": False,
        "msg": msg, "ts": time.time(), "cfg_py": cfg_py,
    })
    return _sensor_py_cache


def start_sensor(force_detect=False):
    """按配置拉起传感器桥；解释器不对就不硬起，直接把原因写进日志。"""
    cfg = _sensor_cfg()
    if not cfg.get("enabled", True):
        return False, "传感器模块已在配置里关闭"

    # 端口上已经有一个桥在跑（比如刚手工起过）——直接接管它的输出，
    # 不然再起一个会撞端口，日志里只会看到一串 BindError。
    try:
        probe = LOCAL.get(_sensor_base() + "/health", timeout=0.6)
        if probe.status_code == 200:
            with state_lock:
                module_state["sensor"].update({
                    "state": "running", "msg": "外部进程（非主控台托管）",
                    "checked": True, "exit_code": None,
                    "started_at": module_state["sensor"].get("started_at")
                    or time.strftime("%Y-%m-%d %H:%M:%S"),
                })
            add_log(f"[sensor] {_sensor_base()} 上已有传感器桥在跑，直接复用")
            return True, "传感器桥已在运行"
    except Exception:
        pass

    info = detect_sensor_python(force=force_detect or not _sensor_py_cache["ok"])
    if not info["ok"]:
        with state_lock:
            module_state["sensor"].update({"state": "missing", "msg": info["msg"]})
        add_log(f"模块 [sensor] 跳过：{info['msg']}")
        add_log("       解决办法：在「系统设置 → 桥接环境 → Bridge Python (conda g1 python.exe)」里填写 conda g1 的 python.exe 并保存")
        return False, info["msg"]

    env = {
        "SHIQIAN_BRIDGE_HOST": cfg.get("host") or "127.0.0.1",
        "SHIQIAN_BRIDGE_PORT": cfg.get("port") or 5011,
        "SHIQIAN_DDS_IFACE_ADDR": cfg.get("ifaceaddr") or "",
        "SHIQIAN_DDS_IFACE_NAME": cfg.get("ifacename") or "",
        "SHIQIAN_MOTOR_COUNT": cfg.get("motorcount") or 29,
        "SHIQIAN_VIDEO_URL": cfg.get("videourl") or "",
        "SHIQIAN_ROBOT_IP": cfg.get("robotip") or "192.168.123.161",
    }
    add_log(f"[sensor] 使用解释器 {info['path']}")
    return start_process("sensor", SENSOR_SCRIPT, python=info["path"], extra_env=env)


# ======================================================================
# 动作模组桥（motion_bridge.py）
# ----------------------------------------------------------------------
#  G1 BVH 管道导出的 .g1motion 在这里入库/回放。和传感器桥一样，
#  回放要走 DDS，必须用 conda g1 的 Python 3.10 解释器。
# ======================================================================
MOTION_SCRIPT = "motion_bridge.py"


def _motion_cfg():
    cfg = load_config()
    return cfg.get("motion", {}) or {}


def _motion_base():
    m = _motion_cfg()
    host = str(m.get("host") or "127.0.0.1")
    try:
        port = int(m.get("port") or 5012)
    except (TypeError, ValueError):
        port = 5012
    return f"http://{host}:{port}"


def _motion_dir():
    m = _motion_cfg()
    d = str(m.get("dir") or "").strip()
    if d:
        return d
    return os.path.join(os.path.dirname(os.path.abspath(__file__)), "motions")


def start_motion(force_detect=False):
    """拉起动作模组桥（复用传感器的解释器探测结果）。"""
    cfg = _motion_cfg()
    if not cfg.get("enabled", True):
        return False, "动作模组模块已在配置里关闭"

    try:
        probe = LOCAL.get(_motion_base() + "/health", timeout=0.6)
        if probe.status_code == 200:
            with state_lock:
                module_state["motion"].update({
                    "state": "running", "msg": "外部进程（非主控台托管）",
                    "checked": True, "exit_code": None,
                    "started_at": module_state["motion"].get("started_at")
                    or time.strftime("%Y-%m-%d %H:%M:%S"),
                })
            add_log(f"[motion] {_motion_base()} 上已有动作桥在跑，直接复用")
            return True, "动作模组桥已在运行"
    except Exception:
        pass

    info = detect_sensor_python(force=force_detect or not _sensor_py_cache["ok"])
    if not info["ok"]:
        with state_lock:
            module_state["motion"].update({"state": "missing", "msg": info["msg"]})
        add_log(f"模块 [motion] 跳过：{info['msg']}")
        add_log("       解决办法：在「系统设置 → 桥接环境 → Bridge Python (conda g1 python.exe)」里填写 conda g1 的 python.exe 并保存")
        return False, info["msg"]

    env = {
        "SHIQIAN_MOTION_HOST": cfg.get("host") or "127.0.0.1",
        "SHIQIAN_MOTION_PORT": cfg.get("port") or 5012,
        "SHIQIAN_MOTION_DIR": _motion_dir(),
        "SHIQIAN_DDS_IFACE_ADDR": cfg.get("ifaceaddr") or "",
        "SHIQIAN_DDS_IFACE_NAME": cfg.get("ifacename") or "",
        "SHIQIAN_ROBOT_IP": cfg.get("robotip") or "192.168.123.161",
        "SHIQIAN_ALLOW_POLICY": "1" if cfg.get("allow_policy") else "0",
        "SHIQIAN_POLICY_ROOT": cfg.get("policy_root") or "",
        "SHIQIAN_POLICY_DIR": cfg.get("policy_dir") or "",
    }
    add_log(f"[motion] 使用解释器 {info['path']}")
    return start_process("motion", MOTION_SCRIPT, python=info["path"], extra_env=env)


# ======================================================================
# 首次见面：视觉桥（vision_bridge.py）+ Livox MID360 状态
# ----------------------------------------------------------------------
#  雷达（192.168.123.120）是 Livox MID360，一直在网上，但机器人新固件
#  默认不启它的驱动，Jetson 上也没有 livox 进程 —— 所以这里只做"在不在线"
#  的探测，不假装能取点云；要真用点云得另编 Livox-SDK2。
# ======================================================================
VISION_SCRIPT = "vision_bridge.py"
VISION_RT = {"present": False, "last_greet": 0.0, "auto_started": False,
             "suppress_until": 0.0}
LIDAR_CACHE = {"ts": 0.0, "online": False, "ip": "192.168.123.120"}


def _vision_cfg():
    return load_config().get("vision", {}) or {}


def _vision_base():
    v = _vision_cfg()
    try:
        port = int(v.get("port") or 5013)
    except (TypeError, ValueError):
        port = 5013
    return f"http://{v.get('host') or '127.0.0.1'}:{port}"


def _console_base():
    port = int(load_config().get("server", {}).get("consoleport") or 5000)
    return f"http://127.0.0.1:{port}"


def _patch_config(section, patch):
    try:
        with open(CONFIG_FILE, encoding="utf-8") as f:
            raw = yaml.safe_load(f) or {}
        raw.setdefault(section, {}).update(patch)
        with open(CONFIG_FILE, "w", encoding="utf-8", newline="\n") as f:
            yaml.safe_dump(raw, f, allow_unicode=True, sort_keys=True)
        return True
    except Exception as e:  # noqa: BLE001
        add_log(f"[vision] 保存配置失败：{e}")
        return False


def start_vision(force_detect=False):
    cfg = _vision_cfg()
    if not cfg.get("enabled", True):
        return False, "视觉模块已在配置里关闭"
    try:
        if LOCAL.get(_vision_base() + "/state", timeout=0.6).status_code == 200:
            with state_lock:
                module_state["vision"].update({
                    "state": "running", "msg": "外部进程（非主控台托管）",
                    "checked": True, "exit_code": None,
                    "started_at": module_state["vision"].get("started_at")
                    or time.strftime("%Y-%m-%d %H:%M:%S"),
                })
            return True, "视觉桥已在运行"
    except Exception:
        pass
    info = detect_sensor_python(force=force_detect or not _sensor_py_cache["ok"])
    if not info["ok"]:
        with state_lock:
            module_state["vision"].update({"state": "missing", "msg": info["msg"]})
        add_log(f"模块 [vision] 跳过：{info['msg']}")
        add_log("       解决办法：在「系统设置 → 桥接环境 → Bridge Python (conda g1 python.exe)」里填写 conda g1 的 python.exe 并保存")
        return False, info["msg"]
    env = {
        "SHIQIAN_VISION_HOST": cfg.get("host") or "127.0.0.1",
        "SHIQIAN_VISION_PORT": cfg.get("port") or 5013,
        "SHIQIAN_VISION_STREAM": cfg.get("stream") or "",
        "SHIQIAN_PRESENT_ON": cfg.get("present_on") or 2.0,
        "SHIQIAN_PRESENT_OFF": cfg.get("present_off") or 4.0,
    }
    add_log(f"[vision] 使用解释器 {info['path']}")
    return start_process("vision", VISION_SCRIPT, python=info["path"], extra_env=env)


def _lidar_status(force=False):
    now = time.time()
    if not force and now - LIDAR_CACHE["ts"] < 15:
        return LIDAR_CACHE
    ip = str((load_config().get("lidar", {}) or {}).get("ip") or "192.168.123.120")
    online = False
    try:
        if os.name == "nt":
            r = subprocess.run(["ping", "-n", "1", "-w", "600", ip],
                               capture_output=True, timeout=6)
        else:
            r = subprocess.run(["ping", "-c", "1", "-W", "1", ip],
                               capture_output=True, timeout=6)
        online = r.returncode == 0
    except Exception:
        pass
    LIDAR_CACHE.update({"ts": now, "online": online, "ip": ip})
    return LIDAR_CACHE


def _vision_loop():
    """检测到"有人出现"的上升沿：播报 + 可选地自动开始接待。"""
    while True:
        time.sleep(1.2)
        cfg = _vision_cfg()
        if not cfg.get("enabled", True):
            continue
        try:
            data = LOCAL.get(_vision_base() + "/state", timeout=2.0).json().get("data") or {}
        except Exception:
            continue
        present = bool(data.get("present"))
        prev = VISION_RT["present"]
        if present and not prev:
            VISION_RT["present"] = True
            faces = len(data.get("faces") or [])
            persons = len(data.get("persons") or [])
            add_log(f"[vision] 首次见面：有人出现（人脸 {faces} / 人形 {persons}）")
            if cfg.get("greet", True) and time.time() - VISION_RT["last_greet"] > 30:
                VISION_RT["last_greet"] = time.time()
                try:
                    LOCAL.post(_sensor_base() + "/tts",
                               json={"text": cfg.get("greet_text") or "你好呀，第一次见。我是时迁。"},
                               timeout=8.0)
                except Exception:
                    pass
            if cfg.get("autostart", True) and time.time() > VISION_RT.get("suppress_until", 0):
                try:
                    on = LOCAL.get(_console_base() + "/api/reception/auto", timeout=3).json()
                    if not (on.get("data") or {}).get("on"):
                        LOCAL.post(_console_base() + "/api/reception/auto",
                                   json={"on": True}, timeout=30)
                        VISION_RT["auto_started"] = True
                        add_log("[vision] 有人靠近，自动接待已开启")
                except Exception as e:  # noqa: BLE001
                    add_log(f"[vision] 自动开启接待失败：{type(e).__name__}")
        elif not present and prev:
            VISION_RT["present"] = False
            add_log("[vision] 人离开了")


threading.Thread(target=_vision_loop, name="vision-auto", daemon=True).start()


@app.route("/api/vision/state", methods=["GET"])
def api_vision_state():
    lidar = _lidar_status()
    payload = {"bridge": False, "present": False, "faces": [], "persons": [],
               "detector": "", "error": ""}
    try:
        d = LOCAL.get(_vision_base() + "/state", timeout=2.0).json().get("data") or {}
        payload.update(d)
        payload["bridge"] = True
    except Exception as e:  # noqa: BLE001
        payload["error"] = f"视觉桥未启动（{type(e).__name__}）"
    payload["lidar"] = {"online": lidar["online"], "ip": lidar["ip"],
                        "note": "Livox MID360 · 驱动未接入" if lidar["online"] else "未上线"}
    payload["autostart"] = bool(_vision_cfg().get("autostart", True))
    payload["greet"] = bool(_vision_cfg().get("greet", True))
    return jsonify({"ok": True, "data": payload})


@app.route("/api/vision/start", methods=["POST"])
def api_vision_start():
    ok, msg = start_vision()
    return jsonify({"ok": ok, "msg": msg})


@app.route("/api/vision/config", methods=["POST"])
def api_vision_config():
    data = request.get_json(silent=True) or {}
    patch = {}
    for k in ("autostart", "greet"):
        if k in data:
            patch[k] = bool(data[k])
    if patch and _patch_config("vision", patch):
        add_log(f"[vision] 配置更新：{patch}")
    return jsonify({"ok": True, "msg": "已保存", "data": _vision_cfg()})


@app.route("/api/vision/snapshot.jpg", methods=["GET"])
def api_vision_snapshot():
    try:
        r = LOCAL.get(_vision_base() + "/snapshot.jpg", timeout=4.0)
        if r.status_code != 200:
            return jsonify({"ok": False, "msg": "暂无画面"}), 404
        return Response(r.content, mimetype="image/jpeg",
                        headers={"Cache-Control": "no-store"})
    except Exception as e:  # noqa: BLE001
        return jsonify({"ok": False, "msg": f"取画面失败：{type(e).__name__}"}), 503


@app.route("/api/vision/stream.mjpg", methods=["GET"])
def api_vision_stream():
    try:
        r = LOCAL.get(_vision_base() + "/stream.mjpg", stream=True,
                      timeout=(2.0, 8.0))
    except Exception as e:  # noqa: BLE001
        return jsonify({"ok": False, "msg": f"视觉流不可用：{type(e).__name__}"}), 503
    ctype = r.headers.get("Content-Type", "multipart/x-mixed-replace; boundary=vframe")

    def gen():
        try:
            for chunk in r.iter_content(8192):
                if chunk:
                    yield chunk
        except Exception:
            return
        finally:
            r.close()

    return Response(gen(), content_type=ctype,
                    headers={"Cache-Control": "no-store", "X-Accel-Buffering": "no"})


@app.route("/api/start", methods=["POST"])
def api_start():
    started, skipped = [], []
    ok, msg = start_sensor(force_detect=True)  # 先起传感器桥，页面一打开就有数据
    (started if ok else skipped).append("sensor")
    ok, msg = start_motion()                 # 动作模组桥（回放用）
    (started if ok else skipped).append("motion")
    ok, msg = start_vision()                 # 视觉桥（首次见面）
    (started if ok else skipped).append("vision")
    for key, script in (("asr", "main.py"), ("redeem", "web_redeem_server.py")):
        ok, msg = start_process(key, script)
        (started if ok else skipped).append(key)
    ok_nav, _ = start_reception_nav(wait_ready=False)
    (started if ok_nav else skipped).append("nav5020")
    if skipped:
        return jsonify({"ok": True, "data": {"started": started, "skipped": skipped},
                        "msg": f"已启动 {len(started)} 个模块，{len(skipped)} 个跳过（详见日志）"})
    return jsonify({"ok": True, "data": {"started": started, "skipped": skipped},
                    "msg": "系统核心模块已启动，1.5 秒后确认状态"})


def _kill_port_listener(port: int):
    """干净释放本机某个桥接端口的遗留进程（支持外部拉起或上次未托管的进程，不弹黑框）。"""
    if os.name != "nt":
        return False
    my_pid = os.getpid()
    flags = 0x08000000
    pids = set()
    try:
        out = subprocess.check_output(
            ["netstat", "-ano", "-p", "TCP"],
            stderr=subprocess.DEVNULL, creationflags=flags, timeout=3.0,
        ).decode("gbk", errors="ignore")
        needle = f":{int(port)}"
        for line in out.splitlines():
            parts = line.split()
            if len(parts) >= 5 and parts[0].upper() == "TCP" and "LISTEN" in parts[3].upper():
                if parts[1].endswith(needle):
                    try:
                        pid = int(parts[4])
                        if pid > 0 and pid != my_pid:
                            pids.add(pid)
                    except ValueError:
                        pass
    except Exception:
        return False
    killed = False
    for pid in pids:
        try:
            subprocess.run(
                ["taskkill", "/PID", str(pid), "/T", "/F"],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                creationflags=flags, timeout=3.0,
            )
            killed = True
        except Exception:
            pass
    return killed



# ======================================================================
# 低延迟急停优化（2026-12-23）：并行下发 + 主控台侧急停锁定
# 说明：只改变主控台内部的调用方式（串行 -> 并行、超时收紧），
#       发往 5011/5012/5020 的路径、方法、请求体完全不变。
# ======================================================================
_ESTOP_POOL = ThreadPoolExecutor(max_workers=8, thread_name_prefix="estop")
_OVERVIEW_POOL = ThreadPoolExecutor(max_workers=8, thread_name_prefix="overview")
ESTOP_CONNECT_TIMEOUT = 0.25   # 连接超时
ESTOP_READ_TIMEOUT = 0.5       # 读取超时：单个桥卡住时最多等 ~0.5s
ESTOP_TOTAL_BUDGET = 0.6       # 三个桥并行，总等待上限

_ESTOP_LOCK = threading.RLock()
ESTOP_LATCH = {"latched": False, "since": None, "released_at": None}
ESTOP_LATCH_MSG = "已处于急停锁定状态，请先点击『解除急停』"


def _estop_latched():
    with _ESTOP_LOCK:
        return bool(ESTOP_LATCH["latched"])


def _estop_block_response():
    return jsonify({"ok": False, "estop_latched": True, "msg": ESTOP_LATCH_MSG}), 423


def _latch_estop(why="全局急停"):
    """立即锁定：拦截新运动指令，关闭自动接待，并抑制视觉自动开启接待 300 秒。"""
    with _ESTOP_LOCK:
        ESTOP_LATCH["latched"] = True
        ESTOP_LATCH["since"] = time.time()
    with RC_AUTO_LOCK:
        was_on = bool(RC_AUTO.get("on"))
        RC_AUTO["on"] = False
        RC_AUTO["note"] = "急停锁定：自动接待已关闭"
    VISION_RT["suppress_until"] = max(float(VISION_RT.get("suppress_until") or 0), time.time() + 300)
    add_log(f"[ESTOP] 已进入急停锁定（{why}）" + ("，自动接待已关闭" if was_on else ""))


def _run_stop_call(name, fn):
    t0 = time.perf_counter()
    res = {"bridge": name, "ok": False, "status": None, "state": "failed", "msg": ""}
    try:
        r = fn()
        res["status"] = r.status_code
        if 200 <= r.status_code < 300:
            res["ok"] = True
            res["state"] = "ok"
        else:
            res["state"] = "http_error"
            res["msg"] = f"HTTP {r.status_code}"
    except requests.exceptions.Timeout:
        res["state"] = "timeout"
        res["msg"] = "超时未响应"
    except requests.exceptions.ConnectionError:
        res["state"] = "unreachable"
        res["msg"] = "未连接"
    except Exception as e:  # noqa: BLE001
        res["state"] = "failed"
        res["msg"] = type(e).__name__
    res["elapsed_ms"] = round((time.perf_counter() - t0) * 1000, 1)
    return res


def _parallel_stop(calls, budget=ESTOP_TOTAL_BUDGET):
    """calls: [(name, callable)]，并行执行，总等待不超过 budget。"""
    t0 = time.perf_counter()
    futs = {name: _ESTOP_POOL.submit(_run_stop_call, name, fn) for name, fn in calls}
    _futures_wait(list(futs.values()), timeout=budget)
    out = {}
    for name, f in futs.items():
        if f.done():
            out[name] = f.result()
        else:
            out[name] = {"bridge": name, "ok": False, "status": None, "state": "timeout",
                         "msg": "超时未响应", "elapsed_ms": round((time.perf_counter() - t0) * 1000, 1)}
    return out, round((time.perf_counter() - t0) * 1000, 1)


def _to_5020():
    return (ESTOP_CONNECT_TIMEOUT, ESTOP_READ_TIMEOUT)


def _pause_nav5020_for_motion(why="主控台动作/规划让出底盘"):
    """在 5012 执行任何动作/上肢/舞蹈/起立前，强制暂停 5020 巡逻队列与导航控制环并稳站，杜绝动作中突然走路摔倒。"""
    try:
        if _reception_nav_alive(timeout=0.4):
            try:
                LOCAL.post(f"http://127.0.0.1:{RECEPTION_NAV_PORT}/api/patrol/pause", json={"reason": why}, timeout=1.5)
            except Exception:
                pass
            LOCAL.post(f"http://127.0.0.1:{RECEPTION_NAV_PORT}/api/stop", json={"why": why}, timeout=0.6)
            time.sleep(0.25)
    except Exception:
        pass


def _motion_5012_busy():
    """查询 5012 是否正在执行上肢/全身动作或规划，用于行走互锁保护。"""
    try:
        r = LOCAL.get(_motion_base() + "/state", timeout=0.8)
        if r.status_code == 200:
            d = r.json()
            if d.get("playing") or d.get("plan_active"):
                return True, "动作/规划正在执行中"
    except Exception:
        pass
    return False, ""


@app.route("/api/stop", methods=["POST"])
def api_stop():
    # 先安全停步（StopMove，绝不 Damp）再关进程
    try:
        LOCAL.post(_motion_base() + "/stop", json={}, timeout=1.0)
    except Exception:
        pass
    _pause_nav5020_for_motion("系统停止前安全停步")
    port_map = {"sensor": 5011, "motion": 5012, "vision": 5013}
    for key, p in processes.items():
        if p is not None and p.poll() is None:
            # 先标 stopping：否则输出泵会把它当成"运行中崩溃"记一笔
            with state_lock:
                module_state[key]["state"] = "stopping"
            p.terminate()
            try:
                p.wait(timeout=2)
            except Exception:
                p.kill()
            add_log(f"模块 [{key}] 已停止")
        elif key in port_map:
            if _kill_port_listener(port_map[key]):
                add_log(f"模块 [{key}] 外部遗留进程(:{port_map[key]})已停止")
        processes[key] = None
        with state_lock:
            module_state[key].update({"state": "stopped", "checked": True, "exit_code": None})
            early_output[key].clear()
    stop_reception_nav()
    return jsonify({"ok": True, "msg": "全部模块已停止（含所有桥接与 5020 导航台）"})


@app.route("/api/restart", methods=["POST"])
def api_restart():
    api_stop()
    time.sleep(1.2)
    api_start()
    return jsonify({"ok": True, "msg": "系统已重启（传感器/动作/视觉/语音/核销/导航5020）"})


@app.route("/api/module/<name>/restart", methods=["POST"])
def api_module_restart(name):
    if name == "nav5020":
        stop_reception_nav()
        time.sleep(0.5)
        ok, msg = start_reception_nav(wait_ready=True)
        return jsonify({"ok": ok, "msg": f"导航台 5020 重启{'成功' if ok else '失败'}：{msg}"}), (200 if ok else 500)

    script_map = {"asr": "main.py", "redeem": "web_redeem_server.py",
                  "mock": "mock_robot_server.py", "sensor": SENSOR_SCRIPT,
                  "motion": MOTION_SCRIPT, "vision": VISION_SCRIPT}
    port_map = {"sensor": 5011, "motion": 5012, "vision": 5013}
    if name not in script_map:
        return jsonify({"ok": False, "msg": "未知模块"})

    if name == "motion":
        try:
            LOCAL.post(_motion_base() + "/stop", json={}, timeout=1.0)
        except Exception:
            pass

    p = processes.get(name)
    if p is not None and p.poll() is None:
        with state_lock:
            module_state[name]["state"] = "stopping"
        p.terminate()
        try:
            p.wait(timeout=2)
        except Exception:
            p.kill()
    elif name in port_map:
        _kill_port_listener(port_map[name])
    processes[name] = None
    with state_lock:
        module_state[name].update({"state": "stopped", "checked": True, "exit_code": None})
        early_output[name].clear()
    time.sleep(0.35)

    if name == "sensor":
        ok, msg = start_sensor(force_detect=True)
    elif name == "vision":
        ok, msg = start_vision(force_detect=True)
    elif name == "motion":
        ok, msg = start_motion(force_detect=True)
    else:
        ok, msg = start_process(name, script_map[name])
    if not ok:
        return jsonify({"ok": False, "msg": f"模块 [{name}] 重启失败：{msg}"})
    return jsonify({"ok": True, "msg": f"模块 [{name}] 已重启，1.5 秒后确认状态"})


@app.route("/api/demo/start", methods=["POST"])
def api_demo_start():
    start_process("mock", "mock_robot_server.py")
    start_process("asr", "main.py")
    start_process("redeem", "web_redeem_server.py")
    add_log("离线演示模式已全量启动（包含模拟机器人）")
    return jsonify({"ok": True, "msg": "离线演示已启动"})

@app.route("/api/demo/stop", methods=["POST"])
def api_demo_stop():
    api_stop()
    return jsonify({"ok": True, "msg": "离线演示已停止"})

def _worker_base():
    """main.py 在托管模式下开的接收口（HTTP 文本入口）"""
    cfg = load_config()
    w = cfg.get("worker", {}) or {}
    host = str(w.get("host") or "127.0.0.1")
    try:
        port = int(w.get("port") or 5010)
    except (TypeError, ValueError):
        port = 5010
    return f"http://{host}:{port}"


@app.route("/api/say", methods=["POST"])
def api_say():
    """
    把一句话投喂给托管中的 main.py。

    子进程的 stdin 被指向 DEVNULL（没有终端），键盘兜底在那边永远读不到东西 ——
    所以文本必须走 HTTP 送进去，替代"对着黑窗口打字"这条不可达的路径。
    """
    data = request.get_json(silent=True) or {}
    text = str(data.get("text") or "").strip()
    if not text:
        return jsonify({"ok": False, "msg": "内容不能为空"})
    if len(text) > 200:
        return jsonify({"ok": False, "msg": "太长了，请控制在 200 字以内"})

    with state_lock:
        st = dict(module_state.get("asr", {}))
    if st.get("state") != "running":
        return jsonify({"ok": False, "msg": "语音主程序没在运行，先点「一键启动系统」"})

    base = _worker_base()
    # 主程序从"进程活着"到"端口开始监听"要经过自检和语音预热（实测 5~10 秒），
    # 所以这里带重试，别让用户刚点启动就投喂时看到一句冷冰冰的"连不上"
    last_error = None
    for attempt in range(3):
        try:
            res = LOCAL.post(f"{base}/input", json={"text": text}, timeout=2.5)
            payload = res.json() if res.content else {}
            if res.status_code == 200 and payload.get("ok", True):
                # 只记长度，不记原话（总原则第 4 条：日志里不出现观众说的话）
                add_log(f"[操控] 已投喂文本 {len(text)} 字，主流程已入队")
                return jsonify({"ok": True, "msg": "已送达，处理结果看「进程与日志」"})
            return jsonify({"ok": False, "msg": payload.get("msg") or f"主程序返回 {res.status_code}"})
        except requests.exceptions.ConnectionError as e:
            last_error = e
            if attempt < 2:
                time.sleep(0.9)
        except Exception as e:
            return jsonify({"ok": False, "msg": f"投喂失败: {type(e).__name__}"})

    with state_lock:
        st = dict(module_state.get("asr", {}))
    proc = processes.get("asr")
    alive = proc is not None and proc.poll() is None
    if alive:
        hint = ("进程还活着，但接收口还没开始监听 —— 多半在做自检和语音预热（实测要 5~10 秒），"
                "等日志里出现「文本接收口」再点一次")
    elif st.get("state") in ("failed", "missing"):
        hint = "主程序没在运行（看上方日志里的退出原因）"
    else:
        hint = "语音主程序未启动，先点「一键启动系统」"
    return jsonify({"ok": False, "msg": f"连不上 {base}（已重试 3 次）：{hint}"})


@app.route("/api/redeem/list", methods=["GET"])
def api_redeem_list():
    codes = []
    today_count = 0
    if os.path.exists(CODES_FILE):
        try:
            with open(CODES_FILE, "r", encoding="utf-8") as f:
                reader = csv.DictReader(f)
                for row in reader:
                    codes.append(row)
                    if row.get("status") == "redeemed":
                        today_count += 1
        except Exception as e:
            add_log(f"读取 codes.csv 异常: {str(e)}")
    else:
        codes = [
            {"code": "XQ8888", "status": "unused", "time": ""},
            {"code": "XQ6666", "status": "redeemed", "time": "2026-06-06 12:00:00"},
            {"code": "XQ9999", "status": "unused", "time": ""}
        ]
    return jsonify({"ok": True, "data": {"codes": codes, "today_count": today_count}, "msg": "获取码池成功"})

@app.route("/api/redeem", methods=["POST"])
def api_redeem():
    data = request.json or {}
    code_to_check = data.get("code", "").strip()
    if not code_to_check:
        return jsonify({"ok": False, "msg": "兑换码不能为空"})
    
    codes = []
    found = False
    today_count = 0
    if os.path.exists(CODES_FILE):
        with open(CODES_FILE, "r", encoding="utf-8") as f:
            reader = csv.DictReader(f)
            fieldnames = reader.fieldnames
            for row in reader:
                if row.get("code") == code_to_check:
                    found = True
                    if row.get("status") == "redeemed":
                        return jsonify({"ok": False, "msg": "该兑换码已被核销过！"})
                    elif row.get("status") == "void":
                        return jsonify({"ok": False, "msg": "该兑换码已作废！"})
                    else:
                        row["status"] = "redeemed"
                        row["time"] = time.strftime("%Y-%m-%d %H:%M:%S")
                if row.get("status") == "redeemed":
                    today_count += 1
                codes.append(row)
        
        if found:
            with open(CODES_FILE, "w", encoding="utf-8", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=fieldnames)
                writer.writeheader()
                writer.writerows(codes)
            add_log(f"核销兑换码成功: {code_to_check}")
            return jsonify({"ok": True, "data": {"today_count": today_count}, "msg": f"核销成功：{code_to_check}"})
    
    return jsonify({"ok": False, "msg": "未在码池中找到该兑换码"})

@app.route("/api/redeem/void", methods=["POST"])
def api_redeem_void():
    data = request.json or {}
    code_to_void = (data.get("code") or "").strip()
    if not os.path.exists(CODES_FILE):
        return jsonify({"ok": False, "msg": "码池文件不存在"})
    with open(CODES_FILE, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        fields, rows = reader.fieldnames, list(reader)
    hit = False
    for row in rows:
        if row.get("code") == code_to_void:
            row["status"] = "void"
            row["time"] = time.strftime("%Y-%m-%d %H:%M:%S")
            hit = True
    if not hit:
        return jsonify({"ok": False, "msg": "未找到该兑换码"})
    with open(CODES_FILE, "w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    add_log(f"兑换码 {code_to_void} 已作废")
    return jsonify({"ok": True, "msg": f"兑换码 {code_to_void} 已作废"})

@app.route("/api/redeem/export", methods=["GET"])
def api_redeem_export():
    if os.path.exists(CODES_FILE):
        return send_file(CODES_FILE, as_attachment=True)
    return jsonify({"ok": False, "msg": "暂无可导出的码池文件"})

# ======================================================================
# 传感器桥代理：页面只跟主控台说话，主控台再转发给 5011 上的桥
# ======================================================================
def _sensor_proxy_get(path, timeout=3.0, stream=False):
    return LOCAL.get(_sensor_base() + path, timeout=timeout, stream=stream)


@app.route("/api/sensors/state", methods=["GET"])
def api_sensors_state():
    try:
        r = _sensor_proxy_get("/state", timeout=2.0)
        return Response(r.content, status=r.status_code,
                        content_type="application/json; charset=utf-8")
    except Exception as e:
        return jsonify({"ok": False, "msg": f"传感器桥未启动（{type(e).__name__}）",
                        "hint": "点「启动全部」或下面的「启动传感器桥」"}), 503


@app.route("/api/sensors/mic/<action>", methods=["POST"])
def api_sensors_mic(action):
    if action not in ("start", "stop"):
        return jsonify({"ok": False, "msg": "未知操作"}), 400
    try:
        body = request.get_json(silent=True) or {}
        r = LOCAL.post(_sensor_base() + f"/mic/{action}", json=body, timeout=8.0)
        add_log(f"[sensor] 麦克风 {action} -> {r.status_code}")
        return Response(r.content, status=r.status_code,
                        content_type="application/json; charset=utf-8")
    except Exception as e:
        return jsonify({"ok": False, "msg": f"麦克风操作失败：{type(e).__name__}"}), 503


@app.route("/api/sensors/segments", methods=["GET"])
def api_sensors_segments():
    try:
        r = _sensor_proxy_get("/segments", timeout=3.0)
        return Response(r.content, status=r.status_code,
                        content_type="application/json; charset=utf-8")
    except Exception as e:
        return jsonify({"ok": False, "data": [], "msg": f"取片段失败：{type(e).__name__}"}), 503


@app.route("/api/sensors/segments/clear", methods=["POST"])
def api_sensors_segments_clear():
    try:
        r = LOCAL.post(_sensor_base() + "/segments/clear", timeout=5.0)
        return Response(r.content, status=r.status_code,
                        content_type="application/json; charset=utf-8")
    except Exception as e:
        return jsonify({"ok": False, "msg": f"清空失败：{type(e).__name__}"}), 503


@app.route("/api/sensors/segments/<seg_id>.wav", methods=["GET"])
def api_sensors_segment_wav(seg_id):
    try:
        r = _sensor_proxy_get(f"/segments/{seg_id}.wav", timeout=10.0)
        if r.status_code != 200:
            return jsonify({"ok": False, "msg": "片段不存在"}), 404
        return Response(r.content, mimetype="audio/wav",
                        headers={"Cache-Control": "no-store"})
    except Exception as e:
        return jsonify({"ok": False, "msg": f"取片段失败：{type(e).__name__}"}), 503


@app.route("/api/sensors/tts", methods=["POST"])
def api_sensors_tts():
    data = request.get_json(silent=True) or {}
    text = str(data.get("text") or "").strip()
    if not text:
        return jsonify({"ok": False, "msg": "内容不能为空"})
    try:
        body = {"text": text}
        if "mode" in data:
            body["mode"] = data["mode"]
        if "async" in data:
            body["async"] = _as_bool(data["async"])
        r = LOCAL.post(_sensor_base() + "/tts", json=body, timeout=30.0)
        payload = r.json() if r.content else {}
        if r.status_code == 200 and payload.get("ok"):
            add_log(f"[sensor] 机器人播报 {len(text)} 字 ({payload.get('mode', 'playstream')})")
        return Response(r.content, status=r.status_code,
                        content_type="application/json; charset=utf-8")
    except Exception as e:
        return jsonify({"ok": False, "msg": f"播报失败：{type(e).__name__}"}), 503


# ======================================================================
# 歌曲点唱：曲库放在主控台 music/ 目录，播放交给传感器桥推给机器人喇叭
# ======================================================================
MUSIC_DIR = os.environ.get("SHIQIAN_MUSIC_DIR") or os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "music")


def _music_wav_info(path):
    try:
        with wave.open(path, "rb") as w:
            sr = w.getframerate()
            ch = w.getnchannels()
            sw = w.getsampwidth()
            n = w.getnframes()
        return (n / float(sr) if sr else 0.0), sr, ch, sw
    except Exception:
        return 0.0, 0, 0, 0


def _music_list():
    out = []
    if not os.path.isdir(MUSIC_DIR):
        return out
    for fn in sorted(os.listdir(MUSIC_DIR)):
        if not fn.lower().endswith(".wav"):
            continue
        p = os.path.join(MUSIC_DIR, fn)
        if not os.path.isfile(p):
            continue
        dur, sr, ch, sw = _music_wav_info(p)
        out.append({
            "file": fn,
            "name": os.path.splitext(fn)[0],
            "dur": round(dur, 2),
            "size": os.path.getsize(p),
            "format": f"{sr}Hz/{ch}ch/{sw * 8}bit",
        })
    return out


DANCE_SEQUENCE = ["sway_groove", "spin_welcome", "tango_step", "waist_drum_full"]


def _music_dance_pick(raw):
    """未传 sequence 时用默认舞曲；显式传入但无合法舞曲 id 时返回 []（由路由报 400，避免误触发配舞）。"""
    if raw is None:
        return list(DANCE_SEQUENCE)
    if not isinstance(raw, (list, tuple)) or not raw:
        return []
    seq = []
    for x in raw:
        sid = str(x or "").strip()
        if sid and sid in DANCE_SEQUENCE and sid not in seq:
            seq.append(sid)
    return seq


def _as_bool(v):
    """宽松但安全地把 JSON/表单值转成布尔，避免 bool("false") == True。"""
    if isinstance(v, str):
        return v.strip().lower() in ("1", "true", "yes", "on", "是")
    return bool(v)


def _music_motion_state():
    info = {"dancing": False, "dance_id": "", "dance_label": "", "dance_loop": False}
    try:
        r = LOCAL.get(_motion_base() + "/wholebody_dance", timeout=1.5)
        if r.status_code == 200:
            d = r.json()
            cur = d.get("current") or {}
            active = bool(d.get("active") or cur.get("active"))
            info.update({
                "dancing": active,
                "dance_id": str(cur.get("id") or ""),
                "dance_label": str(cur.get("label") or ""),
                "dance_loop": bool(cur.get("loop")),
            })
    except Exception:
        pass
    return info


@app.route("/api/music/list", methods=["GET"])
def api_music_list():
    items = _music_list()
    playing, ready, current, pos, dur = False, False, "", 0.0, 0.0
    try:
        r = LOCAL.get(_sensor_base() + "/music/state", timeout=2.0)
        if r.status_code == 200:
            st = r.json()
            playing = bool(st.get("playing"))
            ready = bool(st.get("ready"))
            current = str(st.get("name") or "")
            pos = float(st.get("pos") or 0.0)
            dur = float(st.get("dur") or 0.0)
    except Exception:
        pass
    dance = _music_motion_state()
    return jsonify({"ok": True, "data": items, "dir": MUSIC_DIR,
                    "playing": playing, "ready": ready, "current": current,
                    "pos": pos, "dur": dur, **dance})


@app.route("/api/music/play", methods=["POST"])
def api_music_play():
    data = request.get_json(silent=True) or {}
    fname = os.path.basename(str(data.get("file") or data.get("name") or "").strip())
    if not fname:
        return jsonify({"ok": False, "msg": "请选择歌曲"}), 400
    fpath = os.path.join(MUSIC_DIR, fname)
    if not fname.lower().endswith(".wav") or not os.path.isfile(fpath):
        return jsonify({"ok": False, "msg": "歌曲不存在"}), 404
    want_dance = _as_bool(data.get("dance", False))
    seq = _music_dance_pick(data.get("sequence")) if want_dance else list(DANCE_SEQUENCE)
    if want_dance and not seq:
        return jsonify({"ok": False, "msg": "配舞 sequence 参数无效"}), 400
    label = os.path.splitext(fname)[0]
    try:
        r = LOCAL.post(_sensor_base() + "/music/play", json={"file": fname}, timeout=15.0)
        payload = r.json() if r.content else {}
        if not (r.status_code == 200 and payload.get("ok")):
            return Response(r.content, status=r.status_code,
                            content_type="application/json; charset=utf-8")
        if not want_dance:
            add_log(f"[music] 机器人点唱《{label}》 {payload.get('dur', 0)}s")
            return Response(r.content, status=r.status_code,
                            content_type="application/json; charset=utf-8")

        # 边唱边跳：等音频子进程 READY（起播前）再启动配舞，让歌声和舞步同时开始
        ready = False
        st = {}
        deadline = time.time() + 14.0
        while time.time() < deadline:
            try:
                rs = LOCAL.get(_sensor_base() + "/music/state", timeout=2.0)
                if rs.status_code == 200:
                    st = rs.json()
                    if st.get("ready") and st.get("playing"):
                        ready = True
                        break
                    if not st.get("playing"):
                        break
            except Exception:
                pass
            time.sleep(0.12)
        if not ready:
            try:
                LOCAL.post(_sensor_base() + "/music/stop", json={}, timeout=5.0)
            except Exception:
                pass
            why = st.get("error") or "播放子进程未能就绪"
            return jsonify({"ok": False, "msg": f"唱歌启动失败：{why}"}), 503

        dur = float(payload.get("dur") or st.get("dur") or 0.0)
        _pause_nav5020_for_motion("边唱边跳让出底盘")
        try:
            _ensure_motion_bridge(timeout_s=4.0)
        except Exception:
            pass
        dres = {}
        try:
            rd = LOCAL.post(_motion_base() + "/wholebody_dance", json={
                "loop": True,
                "sequence": seq,
                "max_seconds": max(6.0, dur + 1.0),
            }, timeout=12.0)
            dres = rd.json() if rd.content else {}
        except Exception as e:
            dres = {"ok": False, "msg": f"{type(e).__name__}: {e}"}
        if not dres.get("ok"):
            try:
                LOCAL.post(_sensor_base() + "/music/stop", json={}, timeout=5.0)
            except Exception:
                pass
            add_log(f"[music] 《{label}》配舞启动失败：{dres.get('msg', '')}（已停止唱歌）")
            return jsonify({"ok": False, "msg": f"配舞启动失败：{dres.get('msg') or '运动桥无响应'}；已停止唱歌"}), 409

        add_log(f"[music] 机器人边唱边跳《{label}》 {payload.get('dur', 0)}s（循环配舞 {len(seq)} 支）")
        out = dict(payload)
        out.update({"dance": True, "sequence": seq,
                    "dance_msg": str(dres.get("msg") or ""),
                    "dance_state": dres.get("state") or {}})
        return jsonify(out)
    except Exception as e:
        return jsonify({"ok": False, "msg": f"歌曲播放失败：{type(e).__name__}"}), 503


@app.route("/api/music/dance", methods=["POST"])
def api_music_dance():
    data = request.get_json(silent=True) or {}
    seq = _music_dance_pick(data.get("sequence"))
    if not seq:
        return jsonify({"ok": False, "msg": "配舞 sequence 参数无效"}), 400
    try:
        max_s = float(data.get("max_seconds", 120.0) or 120.0)
    except (TypeError, ValueError):
        max_s = 120.0
    max_s = max(4.0, min(600.0, max_s))
    _pause_nav5020_for_motion("配舞让出底盘")
    try:
        rd = LOCAL.post(_motion_base() + "/wholebody_dance", json={
            "loop": True, "sequence": seq, "max_seconds": max_s,
        }, timeout=12.0)
        payload = rd.json() if rd.content else {}
        if rd.status_code == 200 and payload.get("ok"):
            add_log(f"[music] 启动单独配舞（循环 {len(seq)} 支，最多 {max_s:.0f}s）")
        return Response(rd.content, status=rd.status_code,
                        content_type="application/json; charset=utf-8")
    except Exception as e:
        return jsonify({"ok": False, "msg": f"配舞启动失败：{type(e).__name__}"}), 503


@app.route("/api/music/stop", methods=["POST"])
def api_music_stop():
    ok_any = False
    parts = []
    try:
        r = LOCAL.post(_sensor_base() + "/music/stop", json={}, timeout=10.0)
        payload = r.json() if r.content else {}
        if r.status_code == 200 and payload.get("ok"):
            ok_any = True
            parts.append("已停止唱歌")
    except Exception:
        pass
    try:
        if _music_motion_state().get("dancing"):
            rm = LOCAL.post(_motion_base() + "/stop", json={}, timeout=8.0)
            if rm.status_code == 200:
                ok_any = True
                parts.append("已停止配舞")
    except Exception:
        pass
    if ok_any:
        add_log(f"[music] {'；'.join(parts) if parts else '已停止表演'}")
    return jsonify({"ok": ok_any or True, "msg": "；".join(parts) or "当前没有正在进行的表演"})


@app.route("/api/sensors/volume", methods=["GET", "POST"])
def api_sensors_volume():
    try:
        if request.method == "GET":
            r = LOCAL.get(_sensor_base() + "/volume", timeout=12.0)
        else:
            data = request.get_json(silent=True) or {}
            r = LOCAL.post(_sensor_base() + "/volume", json=data, timeout=15.0)
        return Response(r.content, status=r.status_code,
                        content_type="application/json; charset=utf-8")
    except Exception as e:
        return jsonify({"ok": False, "msg": f"音量接口不可用：{type(e).__name__}"}), 503


@app.route("/api/sensors/lidar", methods=["GET"])
def api_sensors_lidar():
    try:
        r = LOCAL.get(_sensor_base() + "/lidar/state", timeout=3.0)
        return Response(r.content, status=r.status_code,
                        content_type="application/json; charset=utf-8")
    except Exception as e:
        return jsonify({"ok": False, "msg": f"雷达状态不可用：{type(e).__name__}"}), 503


@app.route("/api/sensors/lidar/obstacles", methods=["GET"])
def api_sensors_lidar_obstacles():
    try:
        r = LOCAL.get(_sensor_base() + "/lidar/obstacles", timeout=1.5)
        return Response(r.content, status=r.status_code,
                        content_type="application/json; charset=utf-8")
    except Exception as e:
        return jsonify({"ok": False, "msg": f"避障接口不可用：{type(e).__name__}"}), 503


@app.route("/api/sensors/airharp/note", methods=["POST"])
def api_sensors_airharp_note():
    data = request.get_json(silent=True) or {}
    try:
        r = LOCAL.post(_sensor_base() + "/airharp/note", json=data, timeout=2.0)
        return Response(r.content, status=r.status_code,
                        content_type="application/json; charset=utf-8")
    except Exception as e:
        return jsonify({"ok": False, "msg": f"机器人喇叭接口不可用：{type(e).__name__}"}), 503


@app.route("/api/sensors/airharp/stop", methods=["POST"])
def api_sensors_airharp_stop():
    try:
        r = LOCAL.post(_sensor_base() + "/airharp/stop", json={}, timeout=2.0)
        return Response(r.content, status=r.status_code,
                        content_type="application/json; charset=utf-8")
    except Exception as e:
        return jsonify({"ok": False, "msg": f"停止发声失败：{type(e).__name__}"}), 503


@app.route("/api/sensors/mic.wav", methods=["GET"])
def api_sensors_wav():
    try:
        r = _sensor_proxy_get("/mic.wav", timeout=15.0)
        if r.status_code != 200:
            return jsonify({"ok": False, "msg": "还没有录音，先打开麦克风采一段"}), 404
        return Response(
            r.content, mimetype="audio/wav",
            headers={"Content-Disposition": 'attachment; filename="g1_mic.wav"'},
        )
    except Exception as e:
        return jsonify({"ok": False, "msg": f"取录音失败：{type(e).__name__}"}), 503


@app.route("/api/sensors/video.jpg", methods=["GET"])
def api_sensors_frame():
    try:
        r = _sensor_proxy_get("/video/frame.jpg", timeout=3.0)
        if r.status_code != 200:
            return jsonify({"ok": False, "msg": "暂无画面"}), 404
        return Response(r.content, mimetype="image/jpeg",
                        headers={"Cache-Control": "no-store"})
    except Exception as e:
        return jsonify({"ok": False, "msg": f"取帧失败：{type(e).__name__}"}), 503


@app.route("/api/sensors/video.mjpg", methods=["GET"])
def api_sensors_mjpeg():
    try:
        r = LOCAL.get(_sensor_base() + "/video.mjpg", stream=True,
                      timeout=(2.0, 8.0), headers={"Accept": "multipart/x-mixed-replace"})
    except Exception as e:
        return jsonify({"ok": False, "msg": f"视频流不可用：{type(e).__name__}"}), 503

    ctype = r.headers.get("Content-Type", "multipart/x-mixed-replace; boundary=shiqianframe")

    def generate():
        try:
            for chunk in r.iter_content(8192):
                if chunk:
                    yield chunk
        except Exception:
            return
        finally:
            r.close()

    return Response(generate(), content_type=ctype,
                    headers={"Cache-Control": "no-store", "X-Accel-Buffering": "no"})


@app.route("/api/sensors/start", methods=["POST"])
def api_sensors_start():
    ok, msg = start_sensor(force_detect=True)
    if not ok:
        return jsonify({"ok": False, "msg": msg, "python": _sensor_py_cache["path"] or ""})
    return jsonify({"ok": True, "msg": msg})


@app.route("/api/sensors/info", methods=["GET"])
def api_sensors_info():
    info = detect_sensor_python(force=bool(request.args.get("force")))
    s = _sensor_cfg()
    return jsonify({"ok": True, "data": {
        "python": info["path"] or "",
        "python_ok": info["ok"],
        "python_msg": info["msg"],
        "bridge": _sensor_base(),
        "config": s,
        "candidates": _candidate_pythons(),
    }, "msg": "ok"})


# ======================================================================
# 动作模组 API（转发到 motion_bridge）
# ======================================================================
def _motion_proxy_json(path, timeout=8.0):
    r = LOCAL.get(_motion_base() + path, timeout=timeout)
    return Response(r.content, status=r.status_code,
                    content_type="application/json; charset=utf-8")


def _local_motion_library():
    """动作桥未启动时直接扫描本地 motions/ 目录，保证示例动作和用户导入的动作立即可见。"""
    mdir = _motion_dir()
    if not os.path.isdir(mdir):
        return []
    out = []
    for fn in sorted(os.listdir(mdir)):
        if not fn.lower().endswith((".g1motion", ".npy", ".csv")):
            continue
        p = os.path.join(mdir, fn)
        try:
            st = os.stat(p)
        except OSError:
            continue
        item = {
            "name": fn,
            "size_kb": round(st.st_size / 1024, 1),
            "mtime": time.strftime("%Y-%m-%d %H:%M", time.localtime(st.st_mtime)),
            "ext": os.path.splitext(fn)[1].lower(),
        }
        if fn.lower().endswith(".g1motion"):
            try:
                import zipfile
                with zipfile.ZipFile(p) as z:
                    meta = json.loads(z.read("meta.json").decode("utf-8"))
                item.update({
                    "frames": meta.get("frames"),
                    "fps": meta.get("fps"),
                    "duration": meta.get("duration"),
                    "source": meta.get("source_bvh") or meta.get("source") or "",
                    "note": meta.get("note") or "",
                })
            except Exception:
                pass
        out.append(item)
    return out


def _ensure_motion_bridge(timeout_s=4.0):
    try:
        if LOCAL.get(_motion_base() + "/health", timeout=0.6).status_code == 200:
            return True, "ok"
    except Exception:
        pass
    ok, msg = start_motion(force_detect=False)
    if not ok:
        return False, msg
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        try:
            if LOCAL.get(_motion_base() + "/health", timeout=0.5).status_code == 200:
                return True, "ok"
        except Exception:
            pass
        time.sleep(0.2)
    return False, "动作桥启动超时"


@app.route("/api/motion/state", methods=["GET"])
def api_motion_state():
    try:
        return _motion_proxy_json("/state", timeout=3.0)
    except Exception as e:  # noqa: BLE001
        return jsonify({"ok": False, "msg": f"动作模组桥未启动（{type(e).__name__}，下方为本地动作库）",
                        "library": _local_motion_library(), "session": None, "playing": False}), 200


@app.route("/api/motion/start", methods=["POST"])
def api_motion_start():
    ok, msg = start_motion(force_detect=True)
    return jsonify({"ok": ok, "msg": msg})


@app.route("/api/motion/upload", methods=["POST"])
def api_motion_upload():
    name = (request.args.get("name") or "").strip() or "motion.g1motion"
    raw = request.get_data()
    if not raw:
        return jsonify({"ok": False, "msg": "没有收到文件内容"}), 400
    try:
        r = LOCAL.post(_motion_base() + "/upload", params={"name": name},
                       data=raw, timeout=120.0,
                       headers={"Content-Type": "application/octet-stream"})
        try:
            payload = r.json()
            if r.status_code == 200 and payload.get("ok"):
                add_log(f"[motion] 导入动作模组 {name}")
        except Exception:
            pass
        return Response(r.content, status=r.status_code,
                        content_type="application/json; charset=utf-8")
    except Exception as e:  # noqa: BLE001
        return jsonify({"ok": False, "msg": f"上传失败：{type(e).__name__}"}), 503


@app.route("/api/motion/play", methods=["POST"])
def api_motion_play():
    data = request.get_json(silent=True) or {}
    name = str(data.get("name") or "").strip()
    if not name:
        return jsonify({"ok": False, "msg": "请选择要播放的动作模组"}), 400
    _pause_nav5020_for_motion(f"播放动作 {name} 前锁停底盘")
    body = {"name": name,
            "speed": float(data.get("speed") or 0.5),
            "mode": str(data.get("mode") or "arm_sdk")}
    try:
        r = LOCAL.post(_motion_base() + "/play", json=body, timeout=20.0)
        if r.status_code == 200:
            add_log(f"[motion] 回放 {name} | {body['speed']}x | {body['mode']}")
        return Response(r.content, status=r.status_code,
                        content_type="application/json; charset=utf-8")
    except Exception as e:  # noqa: BLE001
        return jsonify({"ok": False, "msg": f"回放请求失败：{type(e).__name__}"}), 503


@app.route("/api/motion/stop", methods=["POST"])
def api_motion_stop():
    try:
        r = LOCAL.post(_motion_base() + "/stop", timeout=(ESTOP_CONNECT_TIMEOUT, 1.5))
        add_log("[motion] 发送停止")
        return Response(r.content, status=r.status_code,
                        content_type="application/json; charset=utf-8")
    except Exception as e:  # noqa: BLE001
        return jsonify({"ok": False, "msg": f"停止失败：{type(e).__name__}"}), 503


@app.route("/api/motion/delete", methods=["POST"])
def api_motion_delete():
    data = request.get_json(silent=True) or {}
    name = str(data.get("name") or "").strip()
    if not name:
        return jsonify({"ok": False, "msg": "缺少文件名字"}), 400
    try:
        r = LOCAL.post(_motion_base() + "/delete", json={"name": name}, timeout=10.0)
        return Response(r.content, status=r.status_code,
                        content_type="application/json; charset=utf-8")
    except Exception as e:  # noqa: BLE001
        return jsonify({"ok": False, "msg": f"删除失败：{type(e).__name__}"}), 503


@app.route("/api/motion/curve", methods=["GET"])
def api_motion_curve():
    name = (request.args.get("name") or "").strip()
    if not name:
        return jsonify({"ok": False, "msg": "缺少 name"}), 400
    try:
        r = LOCAL.get(_motion_base() + "/curve", params={"name": name}, timeout=15.0)
        return Response(r.content, status=r.status_code,
                        content_type="application/json; charset=utf-8")
    except Exception as e:  # noqa: BLE001
        return jsonify({"ok": False, "msg": f"取曲线失败：{type(e).__name__}"}), 503


@app.route("/api/motion/gentle_arm", methods=["GET", "POST"])
def api_motion_gentle_arm():
    """FSM=200 轻柔上肢快捷动作（A 挥手 / B 展开欢迎 / C 抚胸致谢，腿脚零指令）。"""
    try:
        _ensure_motion_bridge(timeout_s=3.5)
        if request.method == "GET":
            r = LOCAL.get(_motion_base() + "/gentle_arm", timeout=5.0)
        else:
            data = request.get_json(silent=True) or {}
            aid = str(data.get("action_id") or "A").strip().upper()
            hold = float(data.get("hold_sec") or 2.4)
            _pause_nav5020_for_motion(f"上肢动作 {aid} 前锁停底盘")
            r = LOCAL.post(_motion_base() + "/gentle_arm",
                           json={"action_id": aid, "hold_sec": hold}, timeout=10.0)
            if r.status_code == 200:
                add_log(f"[motion] 触发 FSM=200 轻柔手臂动作 {aid}")
        return Response(r.content, status=r.status_code,
                        content_type="application/json; charset=utf-8")
    except Exception as e:  # noqa: BLE001
        return jsonify({"ok": False, "msg": f"轻柔动作桥未响应：{type(e).__name__}"}), 503


@app.route("/api/motion/arm_actions", methods=["GET"])
def api_motion_arm_actions():
    """获取宇树官方内置动作库（23 标准 + 4 长表演）。"""
    try:
        _ensure_motion_bridge(timeout_s=3.5)
        return _motion_proxy_json("/arm_actions", timeout=9.0)
    except Exception as e:  # noqa: BLE001
        return jsonify({"ok": False, "msg": f"动作桥未就绪：{type(e).__name__}"}), 503


@app.route("/api/motion/arm_action", methods=["POST"])
def api_motion_arm_action():
    """下发宇树官方内置动作指令（7106 标准动作 / 7108 长表演），由机器人固件自主执行。"""
    data = request.get_json(silent=True) or {}
    _pause_nav5020_for_motion("宇树内置动作前锁停底盘")
    try:
        ok_b, msg_b = _ensure_motion_bridge(timeout_s=4.0)
        if not ok_b:
            return jsonify({"ok": False, "msg": f"无法启动动作桥：{msg_b}"}), 503
        r = LOCAL.post(_motion_base() + "/arm_action", json=data, timeout=10.0)
        if r.status_code == 200:
            tag = data.get("custom_name") or f"#{data.get('action_id')}"
            add_log(f"[motion] 已下发宇树内置动作 {tag}")
        return Response(r.content, status=r.status_code,
                        content_type="application/json; charset=utf-8")
    except Exception as e:  # noqa: BLE001
        return jsonify({"ok": False, "msg": f"触发宇树内置动作失败：{type(e).__name__}"}), 503


@app.route("/api/motion/wholebody_dance", methods=["GET", "POST"])
def api_motion_wholebody_dance():
    """FSM=200/802 全身手脚联动舞蹈（原厂 RL 平衡器步法 + arm_sdk 上肢同步）。"""
    try:
        ok_b, msg_b = _ensure_motion_bridge(timeout_s=4.0)
        if not ok_b:
            return jsonify({"ok": False, "msg": f"无法启动动作桥：{msg_b}"}), 503
        if request.method == "GET":
            r = LOCAL.get(_motion_base() + "/wholebody_dance", timeout=5.0)
        else:
            data = request.get_json(silent=True) or {}
            if not bool(data.get("dry", False)):
                _pause_nav5020_for_motion("全身舞蹈让出底盘")
            r = LOCAL.post(_motion_base() + "/wholebody_dance", json=data, timeout=10.0)
            if r.status_code == 200:
                did = data.get("dance_id") or data.get("id") or "sway_groove"
                add_log(f"[motion] 启动全身手脚联动舞蹈：{did}")
        return Response(r.content, status=r.status_code,
                        content_type="application/json; charset=utf-8")
    except Exception as e:  # noqa: BLE001
        return jsonify({"ok": False, "msg": f"全身舞蹈触发失败：{type(e).__name__}"}), 503


@app.route("/api/motion/airharp/state", methods=["GET"])
def api_motion_airharp_state():
    try:
        r = LOCAL.get(_motion_base() + "/airharp/state", timeout=2.0)
        return Response(r.content, status=r.status_code,
                        content_type="application/json; charset=utf-8")
    except Exception as e:  # noqa: BLE001
        return jsonify({"ok": False, "active": False, "msg": f"动作桥未连接：{type(e).__name__}"}), 503


@app.route("/api/motion/airharp/start", methods=["POST"])
def api_motion_airharp_start():
    data = request.get_json(silent=True) or {}
    try:
        ok_b, msg_b = _ensure_motion_bridge(timeout_s=4.0)
        if not ok_b:
            return jsonify({"ok": False, "msg": f"无法启动动作桥：{msg_b}"}), 503
        if not bool(data.get("dry", False)):
            _pause_nav5020_for_motion("隔空空气琴指挥让出底盘")
        r = LOCAL.post(_motion_base() + "/airharp/start", json=data, timeout=8.0)
        if r.status_code == 200:
            add_log("[airharp] 已开启隔空空气琴 G1 双臂指挥联动")
        return Response(r.content, status=r.status_code,
                        content_type="application/json; charset=utf-8")
    except Exception as e:  # noqa: BLE001
        return jsonify({"ok": False, "msg": f"隔空空气琴启动失败：{type(e).__name__}"}), 503


@app.route("/api/motion/airharp/target", methods=["POST"])
def api_motion_airharp_target():
    data = request.get_json(silent=True) or {}
    try:
        r = LOCAL.post(_motion_base() + "/airharp/target", json=data, timeout=1.0)
        return Response(r.content, status=r.status_code,
                        content_type="application/json; charset=utf-8")
    except Exception as e:  # noqa: BLE001
        return jsonify({"ok": False, "msg": f"目标下发失败：{type(e).__name__}"}), 503


@app.route("/api/motion/airharp/stop", methods=["POST"])
def api_motion_airharp_stop():
    try:
        r = LOCAL.post(_motion_base() + "/airharp/stop", json={}, timeout=3.0)
        return Response(r.content, status=r.status_code,
                        content_type="application/json; charset=utf-8")
    except Exception as e:  # noqa: BLE001
        return jsonify({"ok": False, "msg": f"停止失败：{type(e).__name__}"}), 503


@app.route("/api/motion/gait_profile", methods=["POST"])
def api_motion_gait_profile():
    """套用宇树固件轻柔步态（API 7107 低速档 + API 7103 降低抬脚高度 + API 7102 正常平衡）。"""
    data = request.get_json(silent=True) or {}
    try:
        ok_b, msg_b = _ensure_motion_bridge(timeout_s=4.0)
        if not ok_b:
            return jsonify({"ok": False, "msg": f"无法启动动作桥：{msg_b}"}), 503
        r = LOCAL.post(_motion_base() + "/gait_profile", json=data, timeout=8.0)
        if r.status_code == 200:
            add_log("[motion] 已套用轻柔步态参数")
        return Response(r.content, status=r.status_code,
                        content_type="application/json; charset=utf-8")
    except Exception as e:  # noqa: BLE001
        return jsonify({"ok": False, "msg": f"轻柔步态下发失败：{type(e).__name__}"}), 503


# ======================================================================
# G1 导航与接待控制台（:5020 reception_app.py）生命周期管理
# ======================================================================
_reception_nav_proc = None
_reception_nav_lock = threading.Lock()
RECEPTION_NAV_PORT = 5020


def _reception_nav_script():
    cands = [
        os.path.join(PKG_ROOT, "激光雷达_交接包_2026-12-22", "reception_app.py"),
        os.path.join(PKG_ROOT, "G1_交接包_2026-12-21", "reception_app.py"),
        os.path.join(PKG_ROOT, "reception_app.py"),
    ]
    for p in cands:
        if os.path.exists(p):
            return p
    return ""


LIDAR_STUDIO_PORT = 8770
_lidar_studio_proc = None
_lidar_studio_lock = threading.Lock()


def _lidar_studio_script():
    cands = [
        os.path.join(PKG_ROOT, "激光雷达_交接包_2026-12-22", "lidar_studio", "server.py"),
        os.path.join(PKG_ROOT, "lidar_studio", "server.py"),
    ]
    for p in cands:
        if os.path.exists(p):
            return p
    return ""


def _lidar_studio_alive(timeout=0.8):
    try:
        r = LOCAL.get(f"http://127.0.0.1:{LIDAR_STUDIO_PORT}/api/v1/health", timeout=timeout)
        return r.status_code == 200
    except Exception:
        return False


def start_lidar_studio(wait_ready=True):
    global _lidar_studio_proc
    if _lidar_studio_alive(timeout=0.6):
        return True, f"黑白雷达探测站已就绪 (:{LIDAR_STUDIO_PORT})"
    script = _lidar_studio_script()
    if not script:
        return False, "未找到 lidar_studio/server.py"
    py = None
    for cand in _candidate_pythons():
        if os.path.exists(cand):
            py = cand
            break
    if not py:
        return False, "未找到桥接 Python（bridge_env/python.exe）"
    with _lidar_studio_lock:
        if _lidar_studio_alive(timeout=0.5):
            return True, f"黑白雷达探测站已就绪 (:{LIDAR_STUDIO_PORT})"
        work_dir = os.path.dirname(script)
        log_dir = os.path.join(work_dir, "output")
        os.makedirs(log_dir, exist_ok=True)
        env = dict(os.environ)
        env["PYTHONUTF8"] = "1"
        env["PYTHONIOENCODING"] = "utf-8"
        flags = 0x08000000 | 0x00000200 if os.name == "nt" else 0
        try:
            lf = open(os.path.join(log_dir, "studio.log"), "ab", buffering=0)
            _lidar_studio_proc = subprocess.Popen(
                [py, "-u", script, "--port", str(LIDAR_STUDIO_PORT)],
                cwd=work_dir, stdout=lf, stderr=subprocess.STDOUT,
                stdin=subprocess.DEVNULL, env=env, creationflags=flags,
            )
            add_log(f"[lidar8770] 已启动黑白雷达探测站 pid={_lidar_studio_proc.pid}")
        except Exception as e:
            return False, f"启动 8770 失败：{type(e).__name__}: {e}"
    if wait_ready:
        for _ in range(20):
            if _lidar_studio_alive(timeout=0.6):
                return True, f"黑白雷达探测站已启动 (:{LIDAR_STUDIO_PORT})"
            time.sleep(0.25)
        return False, "8770 启动超时"
    return True, "正在启动黑白雷达探测站"


def _reception_nav_alive(timeout=1.2):
    try:
        r = LOCAL.get(f"http://127.0.0.1:{RECEPTION_NAV_PORT}/api/whoami", timeout=timeout)
        return r.status_code == 200
    except Exception:
        return False


def start_reception_nav(wait_ready=True):
    global _reception_nav_proc
    url = f"http://127.0.0.1:{RECEPTION_NAV_PORT}/"
    if _reception_nav_alive():
        return True, f"导航接待台已就绪 ({url})"
    script = _reception_nav_script()
    if not script:
        return False, "未找到 G1_交接包_2026-12-21/reception_app.py"
    py = None
    for cand in _candidate_pythons():
        if os.path.exists(cand):
            py = cand
            break
    if not py:
        return False, "未找到桥接 Python（bridge_env/python.exe）"

    with _reception_nav_lock:
        if _reception_nav_alive():
            return True, f"导航接待台已就绪 ({url})"
        work_dir = os.path.dirname(script)
        log_dir = os.path.join(work_dir, "output")
        os.makedirs(log_dir, exist_ok=True)
        log_path = os.path.join(log_dir, "app.log")
        env = dict(os.environ)
        env["PYTHONUTF8"] = "1"
        env["PYTHONIOENCODING"] = "utf-8"
        flags = 0x08000000 | 0x00000200 if os.name == "nt" else 0
        try:
            lf = open(log_path, "ab", buffering=0)
            _reception_nav_proc = subprocess.Popen(
                [py, "-u", script, "--port", str(RECEPTION_NAV_PORT)],
                cwd=work_dir, stdout=lf, stderr=subprocess.STDOUT,
                stdin=subprocess.DEVNULL, env=env, creationflags=flags,
            )
            add_log(f"[nav5020] 已启动 G1 导航接待台 pid={_reception_nav_proc.pid} -> {url}")
        except Exception as e:
            return False, f"启动 5020 失败：{type(e).__name__}: {e}"

    if wait_ready:
        for _ in range(30):
            if _reception_nav_alive(timeout=0.8):
                return True, f"导航接待台已启动 ({url})"
            if _reception_nav_proc is not None and _reception_nav_proc.poll() is not None:
                return False, f"5020 启动后立即退出 (rc={_reception_nav_proc.returncode})，请看 output/app.log"
            time.sleep(0.25)
        return False, "5020 启动超时，请查看 G1_交接包_2026-12-21/output/app.log"
    return True, f"正在启动导航接待台 ({url})"


def stop_reception_nav():
    global _reception_nav_proc
    _pause_nav5020_for_motion("停止导航台")
    with _reception_nav_lock:
        p = _reception_nav_proc
        _reception_nav_proc = None
    stopped_any = False
    if p is not None and p.poll() is None:
        try:
            p.terminate()
            p.wait(timeout=2.5)
        except Exception:
            try:
                p.kill()
            except Exception:
                pass
        stopped_any = True
    if _reception_nav_alive(timeout=0.4):
        if _kill_port_listener(RECEPTION_NAV_PORT):
            stopped_any = True
    if stopped_any:
        add_log("[nav5020] 已停止 G1 导航接待台 (:5020)")
    return True, "已停止"


@app.route("/api/reception_nav/status", methods=["GET"])
def api_reception_nav_status():
    up = _reception_nav_alive(timeout=0.8)
    return jsonify({
        "ok": True,
        "running": up,
        "port": RECEPTION_NAV_PORT,
        "url": f"http://127.0.0.1:{RECEPTION_NAV_PORT}/",
        "script": _reception_nav_script(),
    })


@app.route("/api/reception_nav/start", methods=["POST"])
def api_reception_nav_start():
    ok, msg = start_reception_nav(wait_ready=True)
    return jsonify({
        "ok": ok,
        "msg": msg,
        "url": f"http://127.0.0.1:{RECEPTION_NAV_PORT}/",
    }), (200 if ok else 500)


@app.route("/api/reception_nav/stop", methods=["POST"])
def api_reception_nav_stop():
    ok, msg = stop_reception_nav()
    return jsonify({"ok": ok, "msg": msg})


# ======================================================================
# 2026-12-22 新增：全流程机器人运控 & 户外轻步规划统一接口（5000 一站直控）
# ======================================================================
NAV5020_ALLOWED_PATHS = {
    "state", "start", "stop", "bringup", "estop", "estop/release",
    "goal", "route", "speed_profile", "gait_gentle", "fsm/switch",
    "profile", "voice", "home", "keepout", "checkpoint", "cloud",
    "routes", "routes/parse", "routes/save", "routes/delete",
    "patrol/profile", "patrol/start", "patrol/stop", "patrol/pause",
    "patrol/resume", "patrol/home", "patrol/walk_line",
    "patrol/return_home", "patrol/local_reception",
    "lidar/detections",
    "reception/start", "reception/begin", "reception/abort",
}


def _ov_fetch(fn):
    try:
        return fn(), None
    except Exception as e:  # noqa: BLE001
        return None, e


@app.route("/api/robot/overview", methods=["GET"])
def api_robot_overview():
    """聚合 5011(传感) + 5012(FSM/步态/规划/动作) + 5020(导航/避障/巡逻) 的一站式状态。
    低延迟版：下游 GET 并行请求（路径与参数不变），单个超时收紧到 1.0s。"""
    fresh = (request.args.get("fresh") or "0") == "1"
    out = {"ok": True, "sensor": None, "fsm": None, "plan": None, "nav5020": None, "ts": time.time()}
    t0 = time.perf_counter()
    jobs = {
        "sensor": _OVERVIEW_POOL.submit(_ov_fetch, lambda: LOCAL.get(_sensor_base() + "/state", timeout=(0.3, 1.0))),
        "fsm": _OVERVIEW_POOL.submit(_ov_fetch, lambda: LOCAL.get(
            _motion_base() + "/fsm", params={"fresh": "1" if fresh else "0"}, timeout=(0.3, 1.0))),
        "plan": _OVERVIEW_POOL.submit(_ov_fetch, lambda: LOCAL.get(_motion_base() + "/plan/state", timeout=(0.3, 1.0))),
        "nav": _OVERVIEW_POOL.submit(_ov_fetch, lambda: LOCAL.get(
            f"http://127.0.0.1:{RECEPTION_NAV_PORT}/api/state", timeout=(0.3, 1.0))),
        "lidar": _OVERVIEW_POOL.submit(_ov_fetch, lambda: LOCAL.get(
            f"http://127.0.0.1:{LIDAR_STUDIO_PORT}/api/v1/detections", timeout=(0.3, 1.0))),
    }
    _futures_wait(list(jobs.values()), timeout=1.6)
    got = {}
    for k, f in jobs.items():
        if f.done():
            got[k] = f.result()
        else:
            got[k] = (None, TimeoutError("overview timeout"))

    r, err = got["sensor"]
    if err is not None:
        out["sensor"] = {"ok": False, "msg": "传感器桥 5011 未响应"}
    elif r.status_code == 200:
        try:
            sj = r.json()
            out["sensor"] = {
                "ok": True,
                "dds": sj.get("dds"),
                "link": sj.get("link"),
                "battery": sj.get("battery"),
                "lidar": {
                    "online": (sj.get("lidar") or {}).get("online"),
                    "fps": (sj.get("lidar") or {}).get("frames_per_sec"),
                    "cloud_age_ms": (sj.get("lidar") or {}).get("cloud_age_ms"),
                },
            }
        except Exception:
            out["sensor"] = {"ok": False, "msg": "传感器桥 5011 未响应"}

    r, err = got["fsm"]
    if err is not None:
        out["fsm"] = {"ok": False, "msg": f"动作桥 5012 未响应：{type(err).__name__}"}
    elif r.status_code == 200:
        try:
            out["fsm"] = r.json()
        except Exception as e:
            out["fsm"] = {"ok": False, "msg": f"动作桥 5012 未响应：{type(e).__name__}"}

    r, err = got["plan"]
    if err is not None:
        out["plan"] = {"ok": False}
    elif r.status_code == 200:
        try:
            out["plan"] = r.json()
        except Exception:
            out["plan"] = {"ok": False}

    r, err = got["nav"]
    if err is None and r.status_code == 200:
        try:
            nj = r.json()
            out["nav5020"] = {
                "ok": True,
                "running": nj.get("running"),
                "dry": nj.get("dry"),
                "profile": (nj.get("nav") or {}).get("profile") or nj.get("profile"),
                "bringup": nj.get("bringup"),
                "pose_diag": nj.get("pose_diag"),
                "patrol": nj.get("patrol"),
                "routes": nj.get("routes") or [],
                "voice": nj.get("voice"),
                "keepouts": nj.get("keepouts") or [],
                "map_meta": nj.get("map_meta"),
                "nav": nj.get("nav"),
                "logs": (nj.get("logs") or [])[-12:],
            }
        except Exception:
            out["nav5020"] = {"ok": False, "running": False, "msg": "导航台 5020 未启动"}
    else:
        out["nav5020"] = {"ok": False, "running": False, "msg": "导航台 5020 未启动"}

    rl, errl = got["lidar"]
    if errl is not None:
        out["lidar_detections"] = None
    elif rl.status_code == 200:
        try:
            out["lidar_detections"] = rl.json()
        except Exception:
            out["lidar_detections"] = None
    out["estop_latched"] = _estop_latched()
    out["elapsed_ms"] = round((time.perf_counter() - t0) * 1000, 1)
    return jsonify(out)


@app.route("/api/robot/bringup", methods=["POST"])
def api_robot_bringup():
    """从冷态/蹲姿一键安全起立并切奔跑模式 (801) 或站立平衡 (200)，自动套轻步态。"""
    data = request.get_json(silent=True) or {}
    _pause_nav5020_for_motion("起立前暂停导航")
    try:
        ok_b, msg_b = _ensure_motion_bridge(timeout_s=4.0)
        if not ok_b:
            return jsonify({"ok": False, "msg": f"动作桥未就绪：{msg_b}"}), 503
        r = LOCAL.post(_motion_base() + "/bringup", json=data, timeout=30.0)
        try:
            pj = r.json()
            add_log(f"[robot] 一键起立 -> {pj.get('msg', '')}")
        except Exception:
            pass
        return Response(r.content, status=r.status_code, content_type="application/json; charset=utf-8")
    except Exception as e:
        return jsonify({"ok": False, "msg": f"起立请求失败：{type(e).__name__}: {e}"}), 503


@app.route("/api/robot/fsm", methods=["POST"])
def api_robot_fsm():
    """安全切换机器人模式（run=801 奔跑模式 / walk=200 站立平衡 / stop / release_arm；绝不 Damp）。"""
    data = request.get_json(silent=True) or {}
    _pause_nav5020_for_motion("模式切换前暂停导航")
    try:
        ok_b, msg_b = _ensure_motion_bridge(timeout_s=4.0)
        if not ok_b:
            return jsonify({"ok": False, "msg": f"动作桥未就绪：{msg_b}"}), 503
        r = LOCAL.post(_motion_base() + "/fsm/switch", json=data, timeout=15.0)
        try:
            pj = r.json()
            add_log(f"[robot] 模式切换({data.get('mode')}) -> {pj.get('msg', '')}")
        except Exception:
            pass
        return Response(r.content, status=r.status_code, content_type="application/json; charset=utf-8")
    except Exception as e:
        return jsonify({"ok": False, "msg": f"模式切换失败：{type(e).__name__}: {e}"}), 503


@app.route("/api/robot/arm_sdk_release", methods=["POST"])
def api_robot_arm_sdk_release():
    try:
        ok_b, msg_b = _ensure_motion_bridge(timeout_s=4.0)
        if not ok_b:
            return jsonify({"ok": False, "msg": f"动作桥未就绪：{msg_b}"}), 503
        r = LOCAL.post(_motion_base() + "/arm_sdk/release", json={}, timeout=6.0)
        return Response(r.content, status=r.status_code, content_type="application/json; charset=utf-8")
    except Exception as e:
        return jsonify({"ok": False, "msg": f"释放 arm_sdk 失败：{type(e).__name__}"}), 503


@app.route("/api/robot/move_step", methods=["POST"])
def api_robot_move_step():
    """户外轻步单步点动（前进/后退/左右移/左右轻转，带软斜坡与激光雷达前向障碍保护）。"""
    data = request.get_json(silent=True) or {}
    if not bool(data.get("dry", False)):
        _pause_nav5020_for_motion("单步点动让出底盘")
    try:
        ok_b, msg_b = _ensure_motion_bridge(timeout_s=4.0)
        if not ok_b:
            return jsonify({"ok": False, "msg": f"动作桥未就绪：{msg_b}"}), 503
        r = LOCAL.post(_motion_base() + "/move_step", json=data, timeout=10.0)
        if r.status_code == 200:
            add_log(f"[robot] 单步轻走：{data.get('direction')} dist={data.get('dist_m')} deg={data.get('deg')}")
        return Response(r.content, status=r.status_code, content_type="application/json; charset=utf-8")
    except Exception as e:
        return jsonify({"ok": False, "msg": f"单步执行失败：{type(e).__name__}"}), 503


@app.route("/api/robot/plan/state", methods=["GET"])
def api_robot_plan_state():
    try:
        r = LOCAL.get(_motion_base() + "/plan/state", timeout=3.0)
        return Response(r.content, status=r.status_code, content_type="application/json; charset=utf-8")
    except Exception as e:
        return jsonify({"ok": False, "msg": f"动作桥未响应：{type(e).__name__}"}), 503


@app.route("/api/robot/plan/run", methods=["POST"])
def api_robot_plan_run():
    data = request.get_json(silent=True) or {}
    if not bool(data.get("dry", False)):
        _pause_nav5020_for_motion("运动规划让出底盘")
    try:
        ok_b, msg_b = _ensure_motion_bridge(timeout_s=4.0)
        if not ok_b:
            return jsonify({"ok": False, "msg": f"动作桥未就绪：{msg_b}"}), 503
        r = LOCAL.post(_motion_base() + "/plan/run", json=data, timeout=10.0)
        if r.status_code == 200:
            add_log(f"[robot] 启动运动规划：{data.get('name') or data.get('preset_id') or '自定义'}")
        return Response(r.content, status=r.status_code, content_type="application/json; charset=utf-8")
    except Exception as e:
        return jsonify({"ok": False, "msg": f"规划启动失败：{type(e).__name__}"}), 503


@app.route("/api/robot/plan/stop", methods=["POST"])
def api_robot_plan_stop():
    try:
        r = LOCAL.post(_motion_base() + "/plan/stop", json={}, timeout=(ESTOP_CONNECT_TIMEOUT, 1.5))
        add_log("[robot] 停止运动规划（StopMove）")
        return Response(r.content, status=r.status_code, content_type="application/json; charset=utf-8")
    except Exception as e:
        return jsonify({"ok": False, "msg": f"停止规划失败：{type(e).__name__}"}), 503


@app.route("/api/robot/estop", methods=["POST"])
def api_robot_estop():
    """全局联动急停：同时停 5020 导航急停 + 停 5012 舞蹈/动作/规划 + 停 5011 音乐（绝不 Damp）。
    低延迟版：先锁定主控台，再并行下发三条停止指令（路径/方法/请求体与原版一致）。"""
    _latch_estop("全局急停")
    to = (ESTOP_CONNECT_TIMEOUT, ESTOP_READ_TIMEOUT)
    results, elapsed = _parallel_stop([
        ("motion", lambda: LOCAL.post(_motion_base() + "/stop", json={}, timeout=to)),
        ("nav5020", lambda: LOCAL.post(f"http://127.0.0.1:{RECEPTION_NAV_PORT}/api/estop",
                                       json={"reason": "时迁主控台全局急停"}, timeout=to)),
        ("music", lambda: LOCAL.post(_sensor_base() + "/music/stop", json={}, timeout=to)),
    ])
    labels = {"motion": "动作桥", "nav5020": "导航5020", "music": "音乐"}

    def _desc(k):
        r = results[k]
        if r["ok"]:
            return f"{labels[k]}:{r['status']}"
        return f"{labels[k]}:{r['msg'] or r['state']}"

    parts = " / ".join(_desc(k) for k in ("motion", "nav5020", "music"))
    motion_ok = results["motion"]["ok"]
    nav = results["nav5020"]
    # 5020 未启动（连接被拒绝）时它不可能在驱动底盘，不算失败；超时/报错算失败
    nav_ok = nav["ok"] or nav["state"] == "unreachable"
    ok = bool(motion_ok and nav_ok)
    if ok:
        msg = f"全局急停已生效（StopMove，未卸力）｜{parts}｜{elapsed:.0f}ms"
    else:
        bad = [labels[k] for k in ("motion", "nav5020") if not (results[k]["ok"] or (k == "nav5020" and nav_ok))]
        msg = f"⚠ 急停未完全确认：{'、'.join(bad)} 未响应，请立即使用遥控器/机身急停！｜{parts}｜{elapsed:.0f}ms"
    add_log(f"[ESTOP] {'全局联动急停已触发' if ok else '全局急停部分失败'}（仅 StopMove，未卸力）｜{parts}｜{elapsed:.0f}ms")
    return jsonify({
        "ok": ok,
        "msg": msg,
        "estop_latched": True,
        "elapsed_ms": elapsed,
        "results": results,
        "partial": not ok,
    })


@app.route("/api/robot/estop/release", methods=["POST"])
def api_robot_estop_release():
    """解除主控台侧急停锁定（只解除主控台拦截，不向任何桥/机器人发送指令）。"""
    with _ESTOP_LOCK:
        ESTOP_LATCH["latched"] = False
        ESTOP_LATCH["released_at"] = time.time()
    add_log("[ESTOP] 已解除主控台急停锁定（5020 导航急停如已锁存，请另行点「解除导航急停」）")
    return jsonify({"ok": True, "estop_latched": False,
                    "msg": "已解除主控台急停锁定，可以重新下发运动指令"})


@app.route("/api/lidar/studio/start", methods=["POST"])
def api_lidar_studio_start():
    ok, msg = start_lidar_studio(wait_ready=True)
    return jsonify({"ok": ok, "msg": msg, "port": LIDAR_STUDIO_PORT}), (200 if ok else 500)


@app.route("/api/lidar/detections", methods=["GET"])
def api_lidar_detections():
    """实时机器视角目标识别（优先 8770 黑白探测站，降级 5020）。"""
    for url in (
        f"http://127.0.0.1:{LIDAR_STUDIO_PORT}/api/v1/detections",
        f"http://127.0.0.1:{RECEPTION_NAV_PORT}/api/lidar/detections",
    ):
        try:
            r = LOCAL.get(url, timeout=1.5)
            if r.status_code == 200:
                return Response(r.content, status=200, content_type="application/json; charset=utf-8",
                                headers={"Cache-Control": "no-store"})
        except Exception:
            continue
    return jsonify({"ok": False, "robot_can_see": False, "verdict": "黑白探测站 (8770) 未启动", "objects": []})


@app.route("/api/lidar/map_bw.png", methods=["GET"])
@app.route("/api/nav/map_bw.png", methods=["GET"])
def api_lidar_map_bw_png():
    """实时黑白机器占据栅格 PNG（白=可通行 / 黑=障碍物 / 灰=未探测）。"""
    for url in (
        f"http://127.0.0.1:{LIDAR_STUDIO_PORT}/api/map_bw.png",
        f"http://127.0.0.1:{RECEPTION_NAV_PORT}/api/map_bw.png",
        f"http://127.0.0.1:{RECEPTION_NAV_PORT}/api/map.png",
    ):
        try:
            r = LOCAL.get(url, timeout=2.0)
            if r.status_code == 200 and r.content[:8] == b"\x89PNG\r\n\x1a\n":
                return Response(r.content, status=200, content_type="image/png",
                                headers={"Cache-Control": "no-store"})
        except Exception:
            continue
    return Response(b"", status=503)


@app.route("/api/nav/map.png", methods=["GET"])
def api_nav_map_png():
    try:
        r = LOCAL.get(f"http://127.0.0.1:{RECEPTION_NAV_PORT}/api/map.png", timeout=2.5)
        return Response(r.content, status=r.status_code,
                        content_type=r.headers.get("Content-Type", "image/png"),
                        headers={"Cache-Control": "no-store"})
    except Exception:
        return Response(b"", status=503)


@app.route("/api/nav/<path:subpath>", methods=["GET", "POST"])
def api_nav_proxy(subpath):
    sub = str(subpath or "").strip("/")
    if sub not in NAV5020_ALLOWED_PATHS:
        return jsonify({"ok": False, "msg": f"不支持的导航接口：{sub}"}), 404
    if not _reception_nav_alive(timeout=0.6):
        if request.method == "POST" and sub in (
            "start", "bringup", "profile", "patrol/profile", "patrol/start",
            "patrol/walk_line", "routes/parse", "routes/save", "voice",
        ):
            ok_s, msg_s = start_reception_nav(wait_ready=True)
            if not ok_s:
                return jsonify({"ok": False, "msg": f"导航台 5020 自动启动失败：{msg_s}"}), 503
        else:
            return jsonify({"ok": False, "msg": "导航台 5020 未启动，请先点启动导航台"}), 503
    url = f"http://127.0.0.1:{RECEPTION_NAV_PORT}/api/{sub}"
    try:
        if request.method == "GET":
            r = LOCAL.get(url, timeout=4.0)
        else:
            body = request.get_json(silent=True) or {}
            # 动作与行走互锁保护：5012 正在做动作时禁止下发任何移动指令，防并发摔倒
            if sub in ("goal", "route", "patrol/start", "patrol/walk_line", "patrol/resume", "patrol/home", "patrol/return_home"):
                if not bool(body.get("dry", False)):
                    busy, busy_why = _motion_5012_busy()
                    if busy:
                        return jsonify({"ok": False, "msg": f"⛔ 安全互锁拦截：{busy_why}，禁止同时走路（防止摔倒）！请等动作结束或先停止动作。"}), 409
            to = 30.0 if sub in ("start", "bringup", "fsm/switch") else 10.0
            r = LOCAL.post(url, json=body, timeout=to)
        return Response(r.content, status=r.status_code, content_type="application/json; charset=utf-8")
    except Exception as e:
        return jsonify({"ok": False, "msg": f"导航台 5020 通信失败：{type(e).__name__}: {e}"}), 503



# ======================================================================
# 本地大模型：随包 Ollama / 千逐 9B（qianzhu-9b）
# ----------------------------------------------------------------------
#  控制台自带推理运行时（<包根>\ollama）与千逐 9B 模型
#  （<包根>\ollama_models），默认 127.0.0.1:11434，模型 qianzhu-9b:latest。
#  千逐 9B 带思考能力，必须带 think=false，否则 JSON 会被 thinking 占满、
#  content 为空。也兼容 OpenAI 风格接口。
# ======================================================================
PKG_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BUNDLED_OLLAMA_EXE = os.path.join(PKG_ROOT, "ollama", "ollama.exe")
BUNDLED_MODELS_DIR = os.path.join(PKG_ROOT, "ollama_models")
DATA_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data")
TICKET_FILE = os.path.join(DATA_DIR, "tickets.csv")
TICKET_FIELDS = ["id", "code", "memory", "pattern", "pose", "text", "created", "status"]
PATTERN_NAMES = {"star": "星形", "heart": "心形", "wave": "波浪",
                 "emblem": "校徽", "spark": "光芒", "circle": "圆环"}


def _llm_cfg():
    return load_config().get("llm", {}) or {}


def _llm_base():
    return str(_llm_cfg().get("apiurl") or "http://127.0.0.1:11434").rstrip("/")


def _llm_model_cfg():
    """配置里写的模型名（找不到已安装的千逐模型时兜底）。"""
    return str(_llm_cfg().get("model") or "shiqian-qianzhu-9b:latest")


def _model_mtime(m):
    """Ollama 模型记录的 modified_at 时间戳；解析不了按 0 算（纯函数）。"""
    raw = str((m or {}).get("modified_at") or "")
    try:
        s = re.sub(r"(\.\d{6})\d+", r"\1", raw).replace("Z", "+00:00")
        return datetime.fromisoformat(s).timestamp()
    except Exception:  # noqa: BLE001
        return 0.0


def _pick_latest_model(models, fallback):
    """从 Ollama 模型记录里挑最新的千逐系模型（纯函数），没有就回退配置名。"""
    cand = [m for m in (models or [])
            if isinstance(m, dict) and m.get("name")
            and any(k in str(m["name"]).lower() for k in ("qianzhu", "shiqian"))]
    if not cand:
        return fallback
    return max(cand, key=lambda m: (_model_mtime(m), str(m["name"])))["name"]


def _llm_model():
    """动态选模：Ollama 模式自动用已安装的最新千逐模型，非 Ollama 用配置名。"""
    fallback = _llm_model_cfg()
    if _llm_provider() != "ollama":
        return fallback
    try:
        return _pick_latest_model(_ollama_models(_llm_base()), fallback)
    except Exception:  # noqa: BLE001
        return fallback


def _llm_provider():
    p = str(_llm_cfg().get("provider") or "").strip().lower()
    if p:
        return p
    base = _llm_base()
    return "ollama" if ("11434" in base or "ollama" in base) else "openai"


def _llm_port():
    m = re.match(r"^https?://[^/:]+:(\d+)", _llm_base())
    return int(m.group(1)) if m else 11434


def _ollama_models(base):
    """取 Ollama 已安装的模型记录（含 modified_at）；连不上会抛异常。"""
    r = LOCAL.get(base + "/api/tags", timeout=1.0)
    r.raise_for_status()
    return [m for m in (r.json().get("models") or []) if isinstance(m, dict)]


def _ollama_tags(base):
    """取 Ollama 已安装的模型名列表；连不上会抛异常。"""
    return [m.get("name") for m in _ollama_models(base)]


def _model_in_list(model, models):
    return model in models or any(
        model.split(":")[0] == (m or "").split(":")[0] for m in models)


def llm_chat(messages, json_mode=False, timeout=None, temperature=0.7, max_tokens=400):
    """统一对话入口：默认本机 Ollama，可切 OpenAI 兼容接口。"""
    cfg = _llm_cfg()
    timeout = timeout or float(cfg.get("timeout") or 90)
    base, model, provider = _llm_base(), _llm_model(), _llm_provider()
    if provider == "ollama":
        payload = {"model": model, "messages": messages, "stream": False, "think": False,
                   "keep_alive": -1,
                   "options": {"temperature": temperature, "num_predict": max_tokens, "num_ctx": 2048}}
        if json_mode:
            payload["format"] = "json"
        r = LOCAL.post(base + "/api/chat", json=payload, timeout=timeout)
        r.raise_for_status()
        return ((r.json().get("message") or {}).get("content") or "").strip()
    key = get_secret("llm", "apikey")
    headers = {"Authorization": f"Bearer {key}"} if key else {}
    url = base + "/chat/completions" if base.endswith("/v1") else base + "/v1/chat/completions"
    body = {"model": model, "messages": messages,
            "temperature": temperature, "max_tokens": max_tokens}
    if json_mode:
        body["response_format"] = {"type": "json_object"}
    r = LOCAL.post(url, json=body, headers=headers, timeout=timeout)
    r.raise_for_status()
    return (r.json()["choices"][0]["message"]["content"] or "").strip()


@app.route("/api/llm/status", methods=["GET"])
def api_llm_status():
    base, provider = _llm_base(), _llm_provider()
    configured = _llm_model_cfg()
    model = configured
    models, ok, msg = [], False, ""
    t0 = time.time()
    try:
        if provider == "ollama":
            records = _ollama_models(base)
            models = [m.get("name") for m in records]
            model = _pick_latest_model(records, configured)
            ok = _model_in_list(model, models)
            msg = "本机千逐模型就绪" if ok else f"Ollama 在跑，但没有模型 {model}"
        else:
            models = [model]
            ok, msg = True, "外部接口（未探测）"
    except Exception as e:  # noqa: BLE001
        msg = f"连不上 {base}（{type(e).__name__}）· 点「启动模型」拉起随包千逐模型"
    return jsonify({"ok": ok, "msg": msg, "data": {
        "provider": provider, "model": model, "configured_model": configured,
        "base": base, "models": models, "latency_ms": int((time.time() - t0) * 1000)}})


# ---------------- 小票与礼品码 ----------------
def _ensure_data():
    os.makedirs(DATA_DIR, exist_ok=True)
    if not os.path.exists(TICKET_FILE):
        with open(TICKET_FILE, "w", encoding="utf-8", newline="") as f:
            csv.DictWriter(f, fieldnames=TICKET_FIELDS).writeheader()


def _append_ticket(t):
    _ensure_data()
    with open(TICKET_FILE, encoding="utf-8") as f:
        existing = {row.get("id") for row in csv.DictReader(f)}
    if t.get("id") in existing:
        return False
    with open(TICKET_FILE, "a", encoding="utf-8", newline="") as f:
        csv.DictWriter(f, fieldnames=TICKET_FIELDS).writerow(
            {k: t.get(k, "") for k in TICKET_FIELDS})
    return True


def _next_ticket_id():
    """
    票号： #年-月日-序号（如 #2026-1118-0001）。
    以前是 #2026-0001 这种按天重排的号，跨天必然和昨天的号撞车，
    而 _append_ticket 又按 id 去重 —— 结果第二天的票一张都写不进去。
    """
    _ensure_data()
    today = time.strftime("%Y-%m-%d")
    seq = 0
    with open(TICKET_FILE, encoding="utf-8") as f:
        for row in csv.DictReader(f):
            if (row.get("created") or "").startswith(today):
                seq += 1
    return f"#{time.strftime('%Y-%m%d')}-{seq + 1:04d}"


def _alloc_code():
    """从码池取一个 unused 码；池子空了就追加一个 6 位码。"""
    if os.path.exists(CODES_FILE):
        with open(CODES_FILE, encoding="utf-8") as f:
            reader = csv.DictReader(f)
            fields = reader.fieldnames or ["code", "status", "time"]
            rows = list(reader)
        for row in rows:
            if (row.get("status") or "") == "unused":
                code = row["code"]
                row["status"] = "issued"
                row["time"] = time.strftime("%Y-%m-%d %H:%M:%S")
                with open(CODES_FILE, "w", encoding="utf-8", newline="") as f:
                    w = csv.DictWriter(f, fieldnames=fields)
                    w.writeheader()
                    w.writerows(rows)
                return code
        import random
        code = "".join(random.choice("0123456789") for _ in range(6))
        rows.append({"code": code, "status": "unused", "time": ""})
        with open(CODES_FILE, "w", encoding="utf-8", newline="") as f:
            w = csv.DictWriter(f, fieldnames=fields)
            w.writeheader()
            w.writerows(rows)
        return code
    import random
    return "".join(random.choice("0123456789") for _ in range(6))


RECEPTION_SYSTEM = (
    "你是校园接待机器人 G1 的作品设计师。观众对机器人说一句话，你要把它变成一件可以带走的小作品。\n"
    "只输出一个 JSON 对象，字段如下，不要输出解释、markdown 或代码块：\n"
    "memory: 8~15 个汉字的短句，是这句话的记忆点，要温暖、具体、有画面感；\n"
    "pattern: 从 star/heart/wave/emblem/spark/circle 里选最贴切的一个；\n"
    "pose: 从用户给的姿势列表里选一个最贴切的 id；\n"
    "reply: 机器人对观众说的一句话，20 字以内，口语化、温暖。"
)


@app.route("/api/llm/start", methods=["POST"])
def api_llm_start():
    """没连上本机模型服务时，拉起随包的 Ollama（没有随包才用系统安装的）。"""
    base = _llm_base()
    model = _llm_model_cfg()
    try:
        records = _ollama_models(base)
    except Exception:
        records = None
    if records is not None:
        names = [m.get("name") for m in records]
        model = _pick_latest_model(records, model)
        if _model_in_list(model, names):
            return jsonify({"ok": True, "msg": f"模型服务已在运行（{model}）"})
        return jsonify({"ok": False, "msg": f"端口上已有别的 Ollama 在运行，但没有模型 {model}"}), 409

    bundled = os.path.exists(BUNDLED_OLLAMA_EXE)
    if bundled:
        exe = BUNDLED_OLLAMA_EXE
    else:
        exe = shutil.which("ollama") or os.path.expanduser(
            r"~\AppData\Local\Programs\Ollama\ollama.exe")
        if not os.path.exists(exe):
            return jsonify({"ok": False, "msg": "没找到随包 ollama，可执行文件也不在 PATH 里"}), 404

    env = dict(os.environ)
    env["OLLAMA_VULKAN"] = "0"
    env["OLLAMA_KEEP_ALIVE"] = "-1"
    env["OLLAMA_CONTEXT_LENGTH"] = "2048"
    if os.path.isdir(BUNDLED_MODELS_DIR):
        env["OLLAMA_MODELS"] = BUNDLED_MODELS_DIR
    m = re.match(r"^https?://([^/]+)", base)
    if m:
        env["OLLAMA_HOST"] = m.group(1)
    try:
        flags = 0x08000000 if os.name == "nt" else 0      # CREATE_NO_WINDOW
        subprocess.Popen([exe, "serve"], env=env, cwd=os.path.dirname(exe),
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                         creationflags=flags)
        add_log(f"[llm] 已拉起{'随包' if bundled else '系统'} Ollama serve，等待就绪 …")
    except Exception as e:  # noqa: BLE001
        return jsonify({"ok": False, "msg": f"启动失败：{e}"}), 500
    t0 = time.time()
    while time.time() - t0 < 60:
        try:
            records = _ollama_models(base)
            names = [m.get("name") for m in records]
            latest = _pick_latest_model(records, model)
            if _model_in_list(latest, names):
                return jsonify({"ok": True, "msg": (
                    f"随包千逐模型已就绪（{latest}）" if bundled else f"模型服务已就绪（{latest}）")})
        except Exception:
            pass
        time.sleep(0.8)
    return jsonify({"ok": False, "msg": f"60 秒内没等到模型 {model} 就绪，检查是否被安全软件拦住"}), 504


def _reception_generate(text, poses):
    """
    一句话 → 一件作品。返回可直接 jsonify 的 data 字典。
    自动接待和手动「生成作品」都走这里，避免两套逻辑跑偏。
    """
    pose_hint = "、".join(f"{p.get('id')}={p.get('name')}" for p in poses[:24]) \
        or "（动作库为空，pose 请留空）"
    t0 = time.time()
    fallback = False
    try:
        raw = llm_chat([
            {"role": "system", "content": RECEPTION_SYSTEM},
            {"role": "user", "content": f"观众的话：{text}\n可用姿势：{pose_hint}"},
        ], json_mode=True, max_tokens=320)
        info = json.loads(raw)
    except Exception as e:  # noqa: BLE001
        fallback = True
        info = {"memory": text[:15], "pattern": "star",
                "pose": "",
                "reply": "这句话，我记住了。"}
        add_log(f"[reception] 大模型不可用，走兜底模板：{type(e).__name__}")
    memory = str(info.get("memory") or text).strip()[:24]
    pattern = str(info.get("pattern") or "star").strip().lower()
    if pattern not in PATTERN_NAMES:
        pattern = "star"
    pose = str(info.get("pose") or "").strip()
    if not poses:
        pose = ""                      # 动作库为空就别瞎指一个不存在的动作
    elif pose not in [p.get("id") for p in poses]:
        pose = ""
    ticket = {
        "id": _next_ticket_id(),
        "code": _alloc_code(),
        "memory": memory,
        "pattern": pattern,
        "pose": pose,
        "text": text,
        "created": time.strftime("%Y-%m-%d %H:%M:%S"),
        "status": "issued",
    }
    _append_ticket(ticket)
    ms = int((time.time() - t0) * 1000)
    add_log(f"[reception] {ticket['id']} 「{memory}」 图案={PATTERN_NAMES[pattern]} 姿势={pose} {ms}ms"
            + (" (兜底)" if fallback else ""))
    return {"ticket": ticket, "reply": str(info.get("reply") or ""),
            "pattern_name": PATTERN_NAMES[pattern], "latency_ms": ms,
            "fallback": fallback}


@app.route("/api/reception/generate", methods=["POST"])
def api_reception_generate():
    data = request.get_json(silent=True) or {}
    text = str(data.get("text") or "").strip()
    if not text:
        return jsonify({"ok": False, "msg": "先说一句话再生成"}), 400
    return jsonify({"ok": True, "data": _reception_generate(text, data.get("poses") or []),
                    "msg": "ok"})


@app.route("/api/reception/ticket", methods=["POST"])
def api_reception_save_ticket():
    data = request.get_json(silent=True) or {}
    t = data.get("ticket") or {}
    if not t.get("id"):
        return jsonify({"ok": False, "msg": "缺少小票编号"}), 400
    added = _append_ticket(t)
    if added:
        add_log(f"[reception] 记录出票 {t.get('id')} 礼品码 {t.get('code')}")
    return jsonify({"ok": True, "msg": "已记录" if added else "这张票已经记过了"})


@app.route("/api/reception/today", methods=["GET"])
def api_reception_today():
    _ensure_data()
    today = time.strftime("%Y-%m-%d")
    rows = []
    with open(TICKET_FILE, encoding="utf-8") as f:
        for row in csv.DictReader(f):
            if (row.get("created") or "").startswith(today):
                rows.append(row)
    return jsonify({"ok": True, "data": {"tickets": rows, "count": len(rows)}, "msg": "ok"})


# ======================================================================
# 自动接待：开一次，后面全自动
# ----------------------------------------------------------------------
#  循环（后台线程，1.2 秒一拍）：
#    传感器桥切出一句 → 拿到离线识别文本 → 生成作品 → 机器人播报 reply
#    → 摆姿势 → 记进今日作品。
#  三个原则：
#    1) 不主动启动 Ollama：模型没起就用兜底模板，绝不偷偷拉进程；
#    2) 只处理"开启之后新出现"的句子，不把历史片段重放一遍；
#    3) 同一时刻只处理一条，生成期间不再收音排队（现场不串音）。
# ======================================================================
RC_AUTO = {
    "on": False, "busy": False, "count": 0, "note": "未开启",
    "seen": [], "last": None, "mic": False,
}
RC_AUTO_LOCK = threading.RLock()


def _rc_is_locomotion(name):
    """全身走路类动作（36 列 rl_sar CSV / 名字带走路）不能当上肢姿势回放：
    arm_sdk 只驱动腰和双臂，会把走路步态的腰部前倾套到站立的机器人上，表现为一直弯腰。"""
    n = str(name or "").lower()
    return n.endswith(".csv") or "走路" in n or "walk" in n


def _rc_poses():
    """姿势候选只来自动作库里适合上肢回放的动作，排除全身走路轨迹。"""
    poses = []
    try:
        r = LOCAL.get(_motion_base() + "/state", timeout=1.0)
        for item in (r.json().get("library") or [])[:24]:
            name = item.get("name") or ""
            if name and not _rc_is_locomotion(name):
                poses.append({"id": name,
                              "name": name.replace(".g1motion", "").replace(".csv", "")})
    except Exception:
        pass
    return poses


def _rc_auto_pose(pose):
    if not pose:
        return
    if _rc_is_locomotion(pose):
        add_log(f"[auto] 跳过全身走路动作 {pose}（保持站立，不弯腰）")
        return
    try:
        speed = float((load_config().get("behavior") or {}).get("replay_speed") or 0.5)
        LOCAL.post(_motion_base() + "/play",
                   json={"name": pose, "speed": speed, "mode": "arm_sdk"}, timeout=20.0)
        add_log(f"[auto] 回放姿势 {pose}")
    except Exception as e:  # noqa: BLE001
        add_log(f"[auto] 姿势下发失败：{type(e).__name__}")


def _rc_auto_loop():
    while True:
        time.sleep(1.2)
        if not RC_AUTO["on"] or RC_AUTO["busy"]:
            continue
        try:
            d = LOCAL.get(_sensor_base() + "/state", timeout=2.0).json()
        except Exception:
            RC_AUTO["note"] = "传感器桥没响应，先点「启动传感器桥」"
            continue
        segs = d.get("segments") or []
        if not segs:
            RC_AUTO["note"] = "等待观众说话…"
            continue
        pending = [s for s in segs if s["id"] not in RC_AUTO["seen"]]
        ready = [s for s in pending if (s.get("text") or "").strip()]
        if not ready:
            asr = (d.get("mic") or {}).get("asr") or {}
            if pending and not asr.get("ready"):
                why = asr.get("error") or "vosk 未安装"
                RC_AUTO["note"] = f"切到 {len(pending)} 句，但离线识别没就绪（{why}）"
            elif pending:
                RC_AUTO["note"] = f"切到 {len(pending)} 句，等识别结果…"
            else:
                RC_AUTO["note"] = "等待观众说话…"
            continue
        # 取最新一句，把更早的都标记已读，避免现场有杂音时一直追着旧句子跑
        for old_seg in pending:
            if old_seg["id"] not in RC_AUTO["seen"]:
                RC_AUTO["seen"].append(old_seg["id"])
        seg = ready[-1]
        RC_AUTO["seen"] = RC_AUTO["seen"][-200:]
        text = (seg.get("text") or "").strip()
        if len(text) < 2:
            RC_AUTO["note"] = f"识别到「{text}」，太短不像一句话，跳过"
            continue
        if text == RC_AUTO.get("last_text") and time.time() - RC_AUTO.get("last_text_ts", 0) < 60:
            RC_AUTO["note"] = f"「{text}」刚生成过，跳过重复"
            continue
        RC_AUTO["busy"] = True
        try:
            RC_AUTO["note"] = f"正在为「{text[:14]}」生成作品…"
            data = _reception_generate(text, _rc_poses())
            t = data["ticket"]
            say = (data.get("reply") or t["memory"]).strip()
            try:
                LOCAL.post(_sensor_base() + "/tts", json={"text": say}, timeout=8.0)
            except Exception:
                pass
            if _estop_latched():
                add_log("[auto] 急停锁定中，跳过姿势回放")
            else:
                _rc_auto_pose(t.get("pose"))
            RC_AUTO["count"] += 1
            RC_AUTO["last_text"] = text
            RC_AUTO["last_text_ts"] = time.time()
            RC_AUTO["last"] = {"ticket": t, "reply": say, "text": text,
                               "at": time.strftime("%H:%M:%S")}
            RC_AUTO["note"] = f"已完成 {t['id']}「{t['memory']}」"
            add_log(f"[auto] {t['id']} 「{t['memory']}」← 「{text[:20]}」")
        except Exception as e:  # noqa: BLE001
            RC_AUTO["note"] = f"生成失败：{type(e).__name__}"
            add_log(f"[auto] 生成失败：{type(e).__name__}: {e}")
        finally:
            RC_AUTO["busy"] = False


threading.Thread(target=_rc_auto_loop, name="rc-auto", daemon=True).start()


@app.route("/api/reception/auto", methods=["GET", "POST"])
def api_reception_auto():
    if request.method == "GET":
        with RC_AUTO_LOCK:
            asr = {}
            try:
                asr = (LOCAL.get(_sensor_base() + "/state", timeout=1.5).json()
                       .get("mic") or {}).get("asr") or {}
            except Exception:
                pass
            return jsonify({"ok": True, "data": {
                "on": RC_AUTO["on"], "busy": RC_AUTO["busy"], "count": RC_AUTO["count"],
                "note": RC_AUTO["note"], "last": RC_AUTO["last"],
                "asr_ready": bool(asr.get("ready")), "asr_error": asr.get("error") or ""},
                "msg": "ok"})

    on = bool((request.get_json(silent=True) or {}).get("on"))
    if on:
        ok, msg = start_sensor()
        if not ok:
            return jsonify({"ok": False, "msg": f"传感器桥起不来：{msg}"}), 503
        # 先确认 DDS 真的连上机器人，否则"开启"只是个假动作
        st = {}
        try:
            st = LOCAL.get(_sensor_base() + "/state", timeout=3.0).json()
        except Exception:
            pass
        if not (st.get("dds") or {}).get("ready"):
            why = (st.get("dds") or {}).get("error") or "传感器桥没响应"
            return jsonify({"ok": False,
                            "msg": f"连不上机器人：{why}。检查机器人是否上电、网线是否插好"}), 503
        # 开麦：auto=true 走自动切句
        try:
            LOCAL.post(_sensor_base() + "/mic/start", json={"auto": True}, timeout=10.0)
        except Exception as e:  # noqa: BLE001
            return jsonify({"ok": False, "msg": f"麦克风打不开：{type(e).__name__}"}), 503
        time.sleep(1.2)
        try:
            m = LOCAL.get(_sensor_base() + "/state", timeout=3.0).json().get("mic") or {}
            if m.get("error"):
                return jsonify({"ok": False, "msg": f"麦克风异常：{m['error']}"}), 503
        except Exception:
            pass
        # 只处理开启之后的新句子：把当前已有的 id 全部标记为"看过"
        seen = []
        try:
            segs = LOCAL.get(_sensor_base() + "/state", timeout=2.0).json().get("segments") or []
            seen = [s["id"] for s in segs]
        except Exception:
            pass
        with RC_AUTO_LOCK:
            RC_AUTO.update({"on": True, "busy": False, "count": 0, "seen": seen,
                            "last": None, "note": "已开启，等待观众说话…", "mic": True})
        add_log("[auto] 自动接待已开启（麦克风自动切句 + 离线识别）")
        return jsonify({"ok": True, "msg": "自动接待已开启"})

    with RC_AUTO_LOCK:
        RC_AUTO["on"] = False
        RC_AUTO["note"] = "已关闭"
        RC_AUTO["mic"] = False
    VISION_RT["suppress_until"] = time.time() + 300
    try:
        LOCAL.post(_sensor_base() + "/mic/stop", timeout=8.0)
    except Exception:
        pass
    add_log("[auto] 自动接待已关闭")
    return jsonify({"ok": True, "msg": "自动接待已关闭"})


@app.route("/api/llm/stop", methods=["POST"])
def api_llm_stop():
    """关掉本机模型服务（只杀监听模型端口的那个进程，不碰别的东西）。"""
    base = _llm_base()
    port = _llm_port()
    try:
        LOCAL.get(base + "/api/tags", timeout=1.0)
    except Exception:
        return jsonify({"ok": True, "msg": "模型服务本来就没在跑"})

    pids = _port_pids(port)
    if not pids:
        return jsonify({"ok": False, "msg": f"找不到占用 {port} 的进程"}), 404
    killed = []
    for pid in pids:
        try:
            if os.name == "nt":
                subprocess.run(["taskkill", "/PID", str(pid), "/F"],
                               capture_output=True, timeout=8)
            else:
                os.kill(pid, 15)
            killed.append(pid)
        except Exception as e:  # noqa: BLE001
            add_log(f"[llm] 关闭 PID {pid} 失败：{e}")
    time.sleep(1.0)
    alive = False
    try:
        LOCAL.get(base + "/api/tags", timeout=1.0)
        alive = True
    except Exception:
        alive = False
    if alive:
        return jsonify({"ok": False, "msg": "进程已发信号但端口还在，稍后再试"}), 504
    add_log(f"[llm] 已关闭本机模型服务 Ollama（PID {killed}）")
    return jsonify({"ok": True, "msg": f"已关闭本机模型服务 Ollama（PID {', '.join(map(str, killed))}）"})


def _port_pids(port):
    """谁在监听这个端口（Windows netstat / Linux ss）。"""
    pids = []
    try:
        if os.name == "nt":
            out = subprocess.run(["netstat", "-ano", "-p", "TCP"],
                                 capture_output=True, text=True, timeout=8).stdout
            for line in out.splitlines():
                parts = line.split()
                if len(parts) >= 5 and parts[1].endswith(f":{port}") and parts[3] == "LISTENING":
                    if parts[4].isdigit():
                        pids.append(int(parts[4]))
        else:
            out = subprocess.run(["ss", "-lptn", f"sport = :{port}"],
                                 capture_output=True, text=True, timeout=8).stdout
            import re
            pids = [int(m) for m in re.findall(r"pid=(\d+)", out)]
    except Exception as e:  # noqa: BLE001
        add_log(f"[llm] 查端口失败：{e}")
    return sorted(set(pids))


# ======================================================================
# Promise 主控台 (:7100) 跨设备双向桥接 & X-Shiqian-Token 安全鉴权
# ======================================================================
TAILSCALE_CGNAT_NET = ipaddress.IPv4Network("100.64.0.0/10")
SHIQIAN_TOKEN_HEADER = "X-Shiqian-Token"
_TAILSCALE_IP_CACHE = {"ts": 0.0, "ips": []}
_PROMISE_STATUS_CACHE = {"ts": 0.0, "data": None}

# 即使在 127.0.0.1 回环访问，只要配置了 SHIQIAN_BRIDGE_TOKEN 也需要校验 X-Shiqian-Token 的操控写接口；
# 注意保持本地 GET /api/status 与本地 POST /api/stop 向后兼容桌面启动器。
_LOCAL_COMPAT_PATHS = frozenset({
    "/api/health",
    "/api/avatar/info",
    "/api/status",
    "/api/stop",
    "/api/logs",
    "/api/llm/status",
    "/api/promise/status",
    # 低延迟急停优化：本机急停/停止类接口永不被口令拦截
    "/api/robot/estop",
    "/api/robot/estop/release",
    "/api/motion/stop",
    "/api/nav/stop",
    "/api/robot/plan/stop",
})


def _is_loopback_addr(addr_str):
    raw = str(addr_str or "").strip().lower()
    if raw in ("127.0.0.1", "::1", "localhost"):
        return True
    if raw.startswith("::ffff:127."):
        return True
    try:
        return ipaddress.ip_address(raw).is_loopback
    except ValueError:
        return False


def _is_tailscale_ip(addr_str):
    raw = str(addr_str or "").strip()
    if raw.startswith("::ffff:"):
        raw = raw[7:]
    try:
        ip = ipaddress.ip_address(raw)
        return isinstance(ip, ipaddress.IPv4Address) and ip in TAILSCALE_CGNAT_NET
    except ValueError:
        return False


def _detect_tailscale_ips(force=False):
    now = time.time()
    if not force and (now - _TAILSCALE_IP_CACHE["ts"] < 30.0):
        return list(_TAILSCALE_IP_CACHE["ips"])
    found = set()
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            cand = info[4][0]
            if _is_tailscale_ip(cand):
                found.add(cand)
    except Exception:
        pass
    try:
        if os.name == "nt":
            out = subprocess.run(
                ["ipconfig"], capture_output=True, text=True, timeout=3, errors="ignore"
            ).stdout
            for m in re.findall(r"\b(100\.\d{1,3}\.\d{1,3}\.\d{1,3})\b", out or ""):
                if _is_tailscale_ip(m):
                    found.add(m)
        else:
            out = subprocess.run(
                ["ip", "-4", "-o", "addr"], capture_output=True, text=True, timeout=3, errors="ignore"
            ).stdout
            for m in re.findall(r"\b(100\.\d{1,3}\.\d{1,3}\.\d{1,3})\b", out or ""):
                if _is_tailscale_ip(m):
                    found.add(m)
    except Exception:
        pass
    ips = sorted(found)
    _TAILSCALE_IP_CACHE["ts"] = now
    _TAILSCALE_IP_CACHE["ips"] = ips
    return list(ips)


def _validate_bind_host(host_raw, allow_tailscale=True):
    cleaned = str(host_raw or "127.0.0.1").strip()
    if not cleaned or cleaned.lower() == "localhost" or cleaned == "127.0.0.1":
        return True, "127.0.0.1", ""
    if cleaned.lower() == "tailscale":
        if not allow_tailscale:
            return False, "127.0.0.1", "未启用 allow_tailscale，无法绑定 tailscale 网卡"
        return True, "tailscale", ""
    if cleaned == "0.0.0.0":
        return True, "0.0.0.0", ""
    try:
        ip = ipaddress.ip_address(cleaned)
    except ValueError:
        return False, "127.0.0.1", f"无效的监听地址：{cleaned}"
    if ip.is_loopback:
        return True, "127.0.0.1", ""
    if isinstance(ip, ipaddress.IPv4Address) and ip in TAILSCALE_CGNAT_NET:
        if not allow_tailscale:
            return False, "127.0.0.1", "未启用 allow_tailscale，无法绑定 Tailscale IP"
        return True, cleaned, ""
    if ip.is_private and not ip.is_multicast and not ip.is_unspecified:
        return True, cleaned, ""
    return False, "127.0.0.1", f"安全策略拒绝绑定公网或非法地址：{cleaned}"


def _promise_cfg(cfg=None):
    c = cfg if isinstance(cfg, dict) else load_config()
    pb = dict(c.get("promise_bridge") or {})
    srv = dict(c.get("server") or {})
    url = str(os.environ.get("SHIQIAN_PROMISE_URL") or pb.get("url") or "http://127.0.0.1:7100").strip().rstrip("/")
    if not url:
        url = "http://127.0.0.1:7100"
    ui_path = str(pb.get("ui_path") or "/dev").strip()
    if ui_path and not ui_path.startswith("/"):
        ui_path = "/" + ui_path
    mobile_path = str(pb.get("mobile_path") or "/mobile").strip()
    if mobile_path and not mobile_path.startswith("/"):
        mobile_path = "/" + mobile_path
    token_env = str(pb.get("token_env") or "SHIQIAN_BRIDGE_TOKEN").strip() or "SHIQIAN_BRIDGE_TOKEN"
    if not re.match(r"^[A-Za-z_][A-Za-z0-9_]{1,63}$", token_env):
        token_env = "SHIQIAN_BRIDGE_TOKEN"
    bind_host = str(
        os.environ.get("SHIQIAN_CONSOLE_HOST")
        or pb.get("bind_host")
        or srv.get("bind_host")
        or srv.get("host")
        or "127.0.0.1"
    ).strip()
    return {
        "enabled": bool(pb.get("enabled", True)),
        "url": url,
        "ui_path": ui_path or "/dev",
        "mobile_path": mobile_path or "/mobile",
        "ui_url": url + (ui_path or "/dev"),
        "mobile_url": url + (mobile_path or "/mobile"),
        "token_env": token_env,
        "promise_auth_header": str(pb.get("promise_auth_header") or "").strip(),
        "bind_host": bind_host,
        "allow_tailscale": bool(pb.get("allow_tailscale", True)),
    }


def _bridge_expected_token(pb=None):
    info = pb or _promise_cfg()
    return (os.environ.get(info["token_env"]) or "").strip()


def _auth_public_meta():
    pb = _promise_cfg()
    expected = _bridge_expected_token(pb)
    remote_ip = request.remote_addr or ""
    is_loop = _is_loopback_addr(remote_ip)
    return {
        "header": SHIQIAN_TOKEN_HEADER,
        "token_env": pb["token_env"],
        "token_configured": bool(expected),
        "remote_client": not is_loop,
        "auth_required": (not is_loop) or bool(expected),
        "bind_host": pb["bind_host"],
        "local_tailscale_ips": _detect_tailscale_ips(),
    }


def _verify_shiqian_token_value(presented, expected):
    if not expected or not presented:
        return False
    try:
        return hmac.compare_digest(presented.encode("utf-8"), expected.encode("utf-8"))
    except Exception:
        return False


@app.before_request
def _guard_remote_control():
    path = request.path or "/"
    remote_ip = request.remote_addr or ""
    is_loop = _is_loopback_addr(remote_ip)
    pb = _promise_cfg()

    # 1. 非回环访问时先做网络来源白名单校验（默认仅放行回环 + Tailscale 100.64.0.0/10，除非显式绑定内网/0.0.0.0）
    if not is_loop:
        is_ts = _is_tailscale_ip(remote_ip)
        if is_ts and not pb["allow_tailscale"]:
            add_log(f"[安全] 已拦截未授权 Tailscale 来源访问：{remote_ip} {path}")
            return jsonify({"ok": False, "msg": "Tailscale 跨端访问已在配置中禁用"}), 403
        if not is_ts and pb["bind_host"] not in ("0.0.0.0", remote_ip):
            add_log(f"[安全] 已拦截非受信网段访问：{remote_ip} {path}")
            return jsonify({"ok": False, "msg": "仅允许本机或 Tailscale 私网访问"}), 403

    # 静态资源与首页壳层允许加载，以便跨端浏览器展示界面并输入 X-Shiqian-Token
    if not path.startswith("/api/"):
        return None

    expected = _bridge_expected_token(pb)
    presented = request.headers.get(SHIQIAN_TOKEN_HEADER)

    # 2. 专用入站桥接接口 /api/bridge/* 始终强制要求环境变量密钥与有效 X-Shiqian-Token
    if path.startswith("/api/bridge/"):
        if not expected:
            return jsonify({
                "ok": False,
                "auth_required": True,
                "header": SHIQIAN_TOKEN_HEADER,
                "msg": f"服务端尚未设置环境变量 {pb['token_env']}，远程桥接接口已安全锁定",
            }), 403
        if not _verify_shiqian_token_value(presented or "", expected):
            add_log(f"[安全] 拒绝无效 {SHIQIAN_TOKEN_HEADER} 访问 {path}（来源 {remote_ip}）")
            return jsonify({
                "ok": False,
                "auth_required": True,
                "header": SHIQIAN_TOKEN_HEADER,
                "msg": f"缺少或无效的请求头 {SHIQIAN_TOKEN_HEADER}",
            }), 401
        return None

    # 3. 任何请求只要显式携带了 X-Shiqian-Token 请求头，立即严格校验
    if presented is not None:
        if not expected:
            return jsonify({
                "ok": False,
                "auth_required": True,
                "header": SHIQIAN_TOKEN_HEADER,
                "msg": f"服务端未配置环境变量 {pb['token_env']}，无法校验 {SHIQIAN_TOKEN_HEADER}",
            }), 401
        if not _verify_shiqian_token_value(presented, expected):
            add_log(f"[安全] {SHIQIAN_TOKEN_HEADER} 校验失败：{path}（来源 {remote_ip}）")
            return jsonify({
                "ok": False,
                "auth_required": True,
                "header": SHIQIAN_TOKEN_HEADER,
                "msg": f"{SHIQIAN_TOKEN_HEADER} 口令不匹配",
            }), 401
        return None

    # 4. 跨设备（非 127.0.0.1）访问：仅放行 /api/health 与 /api/avatar/info 供前端初始化，其余接口一律强制鉴权
    if not is_loop:
        if path in ("/api/health", "/api/avatar/info") and request.method == "GET":
            return None
        if not expected:
            return jsonify({
                "ok": False,
                "auth_required": True,
                "header": SHIQIAN_TOKEN_HEADER,
                "msg": f"跨设备访问需先在服务端设置环境变量 {pb['token_env']}",
            }), 403
        return jsonify({
            "ok": False,
            "auth_required": True,
            "header": SHIQIAN_TOKEN_HEADER,
            "msg": f"跨设备操控需携带请求头 {SHIQIAN_TOKEN_HEADER}",
        }), 401

    # 5. 本机回环访问：当已配置 SHIQIAN_BRIDGE_TOKEN 时，对所有远程操控接口校验 X-Shiqian-Token，
    #    同时保持 /api/status 与 /api/stop 等兼容接口免口令可用
    if expected and path not in _LOCAL_COMPAT_PATHS:
        return jsonify({
            "ok": False,
            "auth_required": True,
            "header": SHIQIAN_TOKEN_HEADER,
            "msg": f"已启用桥接安全口令，请在请求头携带 {SHIQIAN_TOKEN_HEADER}（或在顶部远程面板填入会话口令）",
        }), 401

    return None


def _promise_outgoing_headers(pb, include_custom_channel=True):
    headers = {"Accept": "application/json"}
    token = _bridge_expected_token(pb)
    if token:
        headers[SHIQIAN_TOKEN_HEADER] = token
        custom_hdr = pb.get("promise_auth_header") or ""
        if include_custom_channel and custom_hdr and custom_hdr != SHIQIAN_TOKEN_HEADER:
            headers[custom_hdr] = token
    return headers


def _is_url_tailscale(url_str):
    m = re.match(r"^https?://([^/:]+)", str(url_str or "").strip())
    if not m:
        return False
    return _is_tailscale_ip(m.group(1))


def _probe_promise(full=True):
    pb = _promise_cfg()
    token_present = bool(_bridge_expected_token(pb))
    result = {
        "enabled": pb["enabled"],
        "connected": False,
        "url": pb["url"],
        "ui_url": pb["ui_url"],
        "mobile_url": pb["mobile_url"],
        "is_tailscale": _is_url_tailscale(pb["url"]),
        "latency_ms": None,
        "token_env": pb["token_env"],
        "token_configured": token_present,
        "bind_host": pb["bind_host"],
        "local_tailscale_ips": _detect_tailscale_ips(),
        "error": "",
        "promise": None,
    }
    if not pb["enabled"]:
        result["error"] = "已在配置中禁用 Promise 桥接"
        return result

    headers = _promise_outgoing_headers(pb, include_custom_channel=False)
    t0 = time.perf_counter()
    try:
        rh = LOCAL.get(pb["url"] + "/healthz", headers=headers, timeout=1.5)
        latency = int((time.perf_counter() - t0) * 1000)
        result["latency_ms"] = latency
        if rh.status_code != 200:
            result["error"] = f"HTTP {rh.status_code}"
            return result
        hj = rh.json() if rh.content else {}
    except Exception as e:
        result["error"] = f"未连通 ({type(e).__name__})"
        return result

    pinfo = {
        "status": hj.get("status", "ok"),
        "schema_version": hj.get("schema_version", ""),
        "bind_host": hj.get("bind_host", ""),
        "port": hj.get("port", 7100),
        "audit_chain_valid": hj.get("audit_chain_valid", True),
        "audit_checked_rows": hj.get("audit_checked_rows", 0),
        "emergency_frozen": False,
        "active_sse_sessions": 0,
        "agent_states": {},
        "processes": [],
        "batches_count": None,
    }

    if full:
        try:
            ro = LOCAL.get(pb["url"] + "/api/dev/observability", headers=headers, timeout=1.5)
            if ro.status_code == 200 and ro.content:
                oj = ro.json()
                pinfo["emergency_frozen"] = bool(oj.get("emergency_frozen", False))
                pinfo["active_sse_sessions"] = int(oj.get("active_sse_sessions") or 0)
                procs = oj.get("processes") or []
                pinfo["processes"] = procs
                ag = {}
                for pr in procs:
                    nm = str(pr.get("name") or "")
                    if nm.startswith("agent_"):
                        ag[nm.replace("agent_", "")] = pr.get("state", "unknown")
                pinfo["agent_states"] = ag
        except Exception:
            pass

        try:
            rb = LOCAL.get(pb["url"] + "/api/dev/batches", headers=headers, timeout=1.2)
            if rb.status_code == 200 and rb.content:
                bj = rb.json()
                if isinstance(bj, list):
                    pinfo["batches_count"] = len(bj)
        except Exception:
            pass

    result["connected"] = True
    result["promise"] = pinfo
    _PROMISE_STATUS_CACHE["ts"] = time.time()
    _PROMISE_STATUS_CACHE["data"] = {
        "connected": True,
        "url": pb["url"],
        "ui_url": pb["ui_url"],
        "mobile_url": pb["mobile_url"],
        "latency_ms": result["latency_ms"],
        "emergency_frozen": pinfo["emergency_frozen"],
    }
    return result


def _probe_promise_cached():
    now = time.time()
    if _PROMISE_STATUS_CACHE["data"] is not None and (now - _PROMISE_STATUS_CACHE["ts"] < 3.0):
        return dict(_PROMISE_STATUS_CACHE["data"])
    snap = _probe_promise(full=False)
    slim = {
        "connected": snap["connected"],
        "url": snap["url"],
        "ui_url": snap["ui_url"],
        "mobile_url": snap["mobile_url"],
        "latency_ms": snap["latency_ms"],
        "emergency_frozen": bool((snap.get("promise") or {}).get("emergency_frozen", False)),
    }
    _PROMISE_STATUS_CACHE["ts"] = now
    _PROMISE_STATUS_CACHE["data"] = slim
    return slim


@app.route("/api/promise/status", methods=["GET"])
def api_promise_status():
    snap = _probe_promise(full=True)
    msg = "Promise 主控台在线" if snap["connected"] else f"Promise 主控台未连接：{snap['error'] or '离线'}"
    return jsonify({"ok": True, "data": snap, "msg": msg})


@app.route("/api/promise/control", methods=["POST"])
def api_promise_control():
    """从时迁主控台向 Promise 主控台 (:7100) 发送状态检查、任务指令、目标地址切换或紧急停止。"""
    body = request.get_json(silent=True) or {}
    action = str(body.get("action") or "").strip().lower()
    pb = _promise_cfg()

    if action in ("status", "check", "ping"):
        snap = _probe_promise(full=True)
        add_log(f"[promise] 状态巡检 {pb['url']} -> {'在线' if snap['connected'] else snap['error']}")
        return jsonify({
            "ok": snap["connected"],
            "action": "status",
            "data": snap,
            "msg": f"Promise 在线（延迟 {snap['latency_ms']} ms）" if snap["connected"] else f"Promise 未连通：{snap['error']}",
        }), (200 if snap["connected"] else 503)

    if action == "set_url":
        new_url = str(body.get("url") or "").strip().rstrip("/")
        if not new_url or not re.match(r"^https?://[A-Za-z0-9._-]+(?::\d{1,5})?$", new_url):
            return jsonify({"ok": False, "msg": "请输入合法的 http(s)://主机:端口 地址（如 http://127.0.0.1:7100 或 http://100.x.x.x:7100）"}), 400
        if "@" in new_url:
            return jsonify({"ok": False, "msg": "禁止在 URL 中包含明文凭据"}), 400
        problems = save_config({"promise_bridge": {"url": new_url}})
        if problems:
            return jsonify({"ok": False, "msg": "；".join(problems)}), 400
        _PROMISE_STATUS_CACHE["ts"] = 0.0
        snap = _probe_promise(full=True)
        add_log(f"[promise] 已切换 Promise 目标地址为 {new_url}（{'已连通' if snap['connected'] else '暂未连通'}）")
        return jsonify({
            "ok": True,
            "action": "set_url",
            "data": snap,
            "msg": f"已切换至 {new_url}" + (f"（在线 · {snap['latency_ms']}ms）" if snap["connected"] else "（当前未响应）"),
        })

    if not pb["enabled"]:
        return jsonify({"ok": False, "msg": "Promise 桥接已在配置中禁用"}), 400

    if action in ("emergency_stop", "stop", "freeze"):
        reason = str(body.get("reason") or "remote_emergency_stop_from_shiqian").strip()[:180]
        also_local = bool(body.get("also_stop_local", False))
        local_stopped = False
        if also_local:
            try:
                LOCAL.post(_motion_base() + "/stop", timeout=2.0)
            except Exception:
                pass
            api_stop()
            local_stopped = True
            add_log("[promise] 双端急停：已停止本机时迁动作桥与全部托管模块")

        headers = _promise_outgoing_headers(pb, include_custom_channel=True)
        payload = {"actor": "shiqian.console", "reason": reason}
        try:
            r = LOCAL.post(pb["url"] + "/api/devices/emergency-stop", json=payload, headers=headers, timeout=4.0)
            if r.status_code == 401 and pb.get("promise_auth_header"):
                # 若通道专属头未配对，回退仅带 X-Shiqian-Token 触发免 R2 紧急制动
                fallback_hdrs = _promise_outgoing_headers(pb, include_custom_channel=False)
                r = LOCAL.post(pb["url"] + "/api/devices/emergency-stop", json=payload, headers=fallback_hdrs, timeout=4.0)
            rj = r.json() if r.content else {}
            if 200 <= r.status_code < 300:
                _PROMISE_STATUS_CACHE["ts"] = 0.0
                add_log(f"[promise] 已触发 Promise 紧急停止（{pb['url']}）")
                return jsonify({
                    "ok": True,
                    "action": "emergency_stop",
                    "data": {"promise_response": rj, "local_stopped": local_stopped},
                    "msg": "已向 Promise 执行紧急停止" + ("，并同步停止本机全部模块" if local_stopped else ""),
                })
            return jsonify({
                "ok": False,
                "action": "emergency_stop",
                "data": {"promise_response": rj, "local_stopped": local_stopped},
                "msg": f"Promise 返回 HTTP {r.status_code}：{rj.get('detail') or r.text[:120]}",
            }), 502
        except Exception as e:
            return jsonify({
                "ok": False,
                "action": "emergency_stop",
                "data": {"local_stopped": local_stopped},
                "msg": f"无法连接 Promise ({pb['url']})：{type(e).__name__}" + ("（本机模块已先行急停）" if local_stopped else ""),
            }), 503

    if action in ("task", "command", "dispatch"):
        command = str(body.get("command") or body.get("instruction") or "").strip()
        if not command:
            return jsonify({"ok": False, "msg": "任务指令内容不能为空"}), 400
        if len(command) > 500:
            return jsonify({"ok": False, "msg": "任务指令请控制在 500 字以内"}), 400
        target = str(body.get("target") or "agent.jinyan").strip()
        if target not in ("agent.jinyan", "agent.xingluo", "workbench.dev"):
            target = "agent.jinyan"
        risk_tier = str(body.get("risk_tier") or "R0").strip().upper()
        if risk_tier not in ("R0", "R1", "R2"):
            risk_tier = "R0"

        headers = _promise_outgoing_headers(pb, include_custom_channel=True)
        custom_hdr = pb.get("promise_auth_header") or ""
        try:
            # 1) 若配置了 Mobile / Pet 专属通道令牌，优先走对应受控命令端点
            if custom_hdr == "X-Mobile-Token" and _bridge_expected_token(pb):
                r = LOCAL.post(
                    pb["url"] + "/api/mobile/command",
                    json={"target": target, "command": command, "risk_tier": risk_tier, "requires_r2": risk_tier == "R2"},
                    headers=headers,
                    timeout=5.0,
                )
                if 200 <= r.status_code < 300:
                    rj = r.json() if r.content else {}
                    add_log(f"[promise] 已通过 Mobile 通道向 {target} 下发指令（{len(command)} 字）")
                    return jsonify({"ok": True, "action": "task", "data": rj, "msg": f"指令已送达 Promise ({target})"})

            if custom_hdr == "X-Pet-Token" and _bridge_expected_token(pb):
                r = LOCAL.post(
                    pb["url"] + "/api/pet/command",
                    json={"target": target if target != "workbench.dev" else "bridge.orchestrator", "command": command, "risk_tier": risk_tier},
                    headers=headers,
                    timeout=5.0,
                )
                if 200 <= r.status_code < 300:
                    rj = r.json() if r.content else {}
                    add_log(f"[promise] 已通过 Pet 通道向 {target} 下发指令（{len(command)} 字）")
                    return jsonify({"ok": True, "action": "task", "data": rj, "msg": f"指令已送达 Promise ({target})"})

            # 2) 探测 Promise 扩展桥接端点 /api/shiqian/control（若对端提供）
            base_hdrs = _promise_outgoing_headers(pb, include_custom_channel=False)
            rs = LOCAL.post(
                pb["url"] + "/api/shiqian/control",
                json={"action": "task", "target": target, "command": command, "risk_tier": risk_tier},
                headers=base_hdrs,
                timeout=3.5,
            )
            if 200 <= rs.status_code < 300:
                rj = rs.json() if rs.content else {}
                add_log(f"[promise] 已向 Promise 桥接端点下发任务 -> {target}（{len(command)} 字）")
                return jsonify({"ok": True, "action": "task", "data": rj, "msg": f"任务已送达 Promise ({target})"})

            # 3) 标准 Promise Core (:7100) 协同通道：写入审计链并实时推送 SSE 状态事件到 Promise 工作台
            agent_key = "xingluo" if "xingluo" in target else "jinyan"
            ra = LOCAL.post(
                pb["url"] + "/api/dev/agent-state",
                json={
                    "agent": agent_key,
                    "state": "bridging",
                    "detail": f"[时迁远程指令 -> {target}] {command}"[:200],
                },
                headers=base_hdrs,
                timeout=4.0,
            )
            if 200 <= ra.status_code < 300:
                rj = ra.json() if ra.content else {}
                add_log(f"[promise] 已向 Promise ({agent_key}) 同步远程任务事件（{len(command)} 字）")
                return jsonify({
                    "ok": True,
                    "action": "task",
                    "data": rj,
                    "msg": f"任务指令已同步至 Promise 主控台（{target}）",
                })
            return jsonify({
                "ok": False,
                "action": "task",
                "msg": f"Promise 返回 HTTP {ra.status_code}：{ra.text[:120]}",
            }), 502
        except Exception as e:
            return jsonify({
                "ok": False,
                "action": "task",
                "msg": f"连接 Promise 失败 ({pb['url']})：{type(e).__name__}",
            }), 503

    return jsonify({"ok": False, "msg": f"不支持的远程控制动作：{action}（支持 status / task / emergency_stop / set_url）"}), 400


@app.route("/api/bridge/status", methods=["GET"])
def api_bridge_inbound_status():
    """供 Promise 主控台或跨设备节点（携带 X-Shiqian-Token）读取时迁实时状态。"""
    resp = api_status()
    payload = resp.get_json() if hasattr(resp, "get_json") else {}
    return jsonify({
        "ok": True,
        "service": "shiqian_console",
        "version": "1.1.2",
        "data": (payload or {}).get("data", {}),
        "msg": "时迁主控台在线",
    })


@app.route("/api/bridge/control", methods=["POST"])
def api_bridge_inbound_control():
    """供 Promise 主控台或跨端节点（携带 X-Shiqian-Token）反向操控时迁主控台。"""
    body = request.get_json(silent=True) or {}
    action = str(body.get("action") or "").strip().lower()

    if action in ("status", "ping"):
        return api_bridge_inbound_status()

    if action in ("emergency_stop", "stop", "stop_all"):
        try:
            LOCAL.post(_motion_base() + "/stop", timeout=2.0)
        except Exception:
            pass
        try:
            LOCAL.post(f"http://127.0.0.1:{RECEPTION_NAV_PORT}/api/estop",
                       json={"reason": "主控台急停"}, timeout=1.5)
        except Exception:
            pass
        api_stop()
        add_log(f"[bridge] 收到跨端紧急停止指令（来源 {request.remote_addr}），已停止全部模块")
        return jsonify({"ok": True, "action": "emergency_stop", "msg": "时迁主控台已执行紧急停止"})

    if action in ("start", "start_all"):
        add_log(f"[bridge] 收到跨端一键启动指令（来源 {request.remote_addr}）")
        return api_start()

    if action == "restart_module":
        mod_name = str(body.get("module") or "").strip()
        add_log(f"[bridge] 收到跨端重启模块 [{mod_name}] 指令（来源 {request.remote_addr}）")
        return api_module_restart(mod_name)

    if action == "tts":
        text = str(body.get("text") or body.get("command") or "").strip()
        if not text:
            return jsonify({"ok": False, "msg": "播报内容不能为空"}), 400
        try:
            r = LOCAL.post(_sensor_base() + "/tts", json={"text": text}, timeout=8.0)
            add_log(f"[bridge] 跨端触发机器人 TTS 播报（{len(text)} 字）")
            return Response(r.content, status=r.status_code, content_type="application/json; charset=utf-8")
        except Exception as e:
            return jsonify({"ok": False, "msg": f"TTS 播报失败：{type(e).__name__}"}), 503

    if action == "say":
        return api_say()

    return jsonify({"ok": False, "msg": f"未知桥接动作：{action}"}), 400


@app.route("/api/logs", methods=["GET"])
def api_logs():
    with logs_lock:
        recent = list(logs_buffer)[-100:]
    return jsonify({"ok": True, "data": recent, "msg": "获取日志成功",
                    "capacity": LOG_MAX, "total_kept": len(recent)})


def _start_extra_listener(bind_ip, port):
    from werkzeug.serving import make_server
    srv = make_server(bind_ip, port, app, threaded=True)
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    return srv



_LATCH_BLOCK_POST_PATHS = frozenset({
    "/api/motion/play",
    "/api/motion/gentle_arm",
    "/api/motion/arm_action",
    "/api/motion/wholebody_dance",
    "/api/motion/airharp/start",
    "/api/motion/airharp/target",
    "/api/robot/bringup",
    "/api/robot/move_step",
    "/api/robot/plan/run",
    "/api/music/dance",
    "/api/reception/auto",
})
_LATCH_NAV_ALLOW = frozenset({"stop", "estop", "patrol/stop", "reception/abort", "state"})


@app.before_request
def _guard_estop_latch():
    """急停锁定期间拦截新的运动/舞蹈/规划/导航启动指令（停止类接口一律放行）。"""
    if request.method != "POST" or not _estop_latched():
        return None
    path = request.path or ""
    if path in _LATCH_BLOCK_POST_PATHS:
        if path == "/api/reception/auto" and not bool((request.get_json(silent=True) or {}).get("on")):
            return None
        add_log(f"[ESTOP] 急停锁定中，已拦截 {path}")
        return _estop_block_response()
    if path == "/api/robot/fsm":
        mode = str((request.get_json(silent=True) or {}).get("mode") or "").strip().lower()
        if mode != "stop":
            add_log(f"[ESTOP] 急停锁定中，已拦截 {path}({mode})")
            return _estop_block_response()
    if path == "/api/music/play":
        if _as_bool((request.get_json(silent=True) or {}).get("dance", False)):
            add_log(f"[ESTOP] 急停锁定中，已拦截 {path}(dance)")
            return _estop_block_response()
    if path.startswith("/api/nav/"):
        sub = path[len("/api/nav/"):].strip("/")
        if sub not in _LATCH_NAV_ALLOW:
            add_log(f"[ESTOP] 急停锁定中，已拦截 {path}")
            return _estop_block_response()
    return None


if __name__ == "__main__":
    cfg = load_config()
    port = int((cfg.get("server") or {}).get("consoleport") or 5000)
    pb = _promise_cfg(cfg)
    raw_host = pb["bind_host"]
    ok_h, target_host, err_h = _validate_bind_host(raw_host, pb["allow_tailscale"])
    if not ok_h:
        add_log(f"[安全] {err_h}，已回退监听 127.0.0.1")
        target_host = "127.0.0.1"

    extra_bound = []
    primary_host = "127.0.0.1"
    if target_host == "0.0.0.0":
        primary_host = "0.0.0.0"
    elif target_host == "tailscale":
        ts_ips = _detect_tailscale_ips(force=True)
        for tip in ts_ips:
            try:
                _start_extra_listener(tip, port)
                extra_bound.append(f"{tip}:{port}")
            except Exception as exc:
                add_log(f"[网络] Tailscale 网卡 {tip}:{port} 监听失败：{exc}")
        if not extra_bound:
            add_log("[网络] 未检测到活动的 Tailscale (100.x) 网卡，当前仅监听 127.0.0.1")
    elif target_host != "127.0.0.1":
        try:
            _start_extra_listener(target_host, port)
            extra_bound.append(f"{target_host}:{port}")
        except Exception as exc:
            add_log(f"[网络] 额外监听 {target_host}:{port} 失败（{exc}），保留 127.0.0.1:{port}")

    token_configured = bool(_bridge_expected_token(pb))
    listen_desc = f"{primary_host}:{port}" + (f" + {', '.join(extra_bound)}" if extra_bound else "")
    add_log(f"时迁主控台 1.1.0 后端启动中，监听 {listen_desc}")
    add_log(
        f"[桥接] Promise 目标：{pb['url']} | 鉴权头：{SHIQIAN_TOKEN_HEADER} "
        f"({pb['token_env']}={'已配置' if token_configured else '未设置'})"
    )
    add_log(f"[配置] 密钥存放位置：{secret_backend()}；config.yaml 不含任何密钥")
    # 随主控台后台自动拉起 G1 导航接待台 (:5020) 与动作桥 (:5012)，打开即见本地动作库与宇树官方动作库
    if os.environ.get("SHIQIAN_AUTO_NAV5020", "1") != "0":
        threading.Thread(target=lambda: start_reception_nav(wait_ready=False),
                         name="auto-nav5020", daemon=True).start()
    if os.environ.get("SHIQIAN_AUTO_MOTION5012", "1") != "0":
        threading.Thread(target=lambda: start_motion(force_detect=False),
                         name="auto-motion5012", daemon=True).start()
    app.run(host=primary_host, port=port, debug=False, threaded=True)
