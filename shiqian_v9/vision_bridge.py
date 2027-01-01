#!/usr/bin/env python3
# -*- coding: utf-8 -*-
r"""
视觉桥（vision bridge）—— 首次见面确认
=====================================

为什么单独一个进程：
    主控台便携版的 runtime 是 Python 3.14，没有 numpy/cv2；
    检测要跑 OpenCV，所以和传感器桥一样用 conda g1（Python 3.10）单跑，
    主控台只代理 /state 和画面。

数据来源：
    http://192.168.123.164:8081/stream  机载 MJPEG（g1cam.service 提供）
    取不到时退回 http://127.0.0.1:5011/video/frame.jpg（传感器桥转发的那一路）

检测策略（都跑在本机 CPU 上，不依赖外网）：
    face    ：YuNet（230KB 的 DNN 人脸检测），1~4 米正面/半侧脸最稳，判断"有人在看你"
    person  ：可选，放 models/yolov8n.onnx 才启用（人形框），没有就只靠人脸
    present ：两者任一命中并持续 PRESENT_ON 秒算"有人在场"，
              连续 PRESENT_OFF 秒都没有才判"走了"（滞回，避免闪断）

为什么不用 YOLO：
    YOLOv8n/YOLO11n 更准，但要先有 onnx 权重（这台机器下载 GitHub Release 被拦）。
    代码里留了位置：把 yolov8n.onnx 放到 models/ 下，自动叠一层人形检测（cv2.dnn），
    没有也能跑，只靠 YuNet 的人脸。

对外接口（默认 127.0.0.1:5013）：
    GET /state         {"present":bool,"faces":n,"persons":n,"fps":..,...}
    GET /snapshot.jpg  最新一帧（画了框）
    GET /stream.mjpg   带框的 MJPEG（页面里直接 <img>）
    POST /config       {"greet":true,...} 目前只改运行期开关
"""

import json
import os
import threading
import time
import urllib.request
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

HOST = os.environ.get("SHIQIAN_VISION_HOST", "127.0.0.1")
PORT = int(os.environ.get("SHIQIAN_VISION_PORT", "5013") or 5013)

# ★★★ CPU 闸门（2026-12-11 实测：这层原来吃掉 473% CPU，机器卡死）★★★
#
# 真因：OpenCV DNN 和 onnxruntime 默认**按 CPU 核数开线程**（本机 8 核）。
#   每 0.33 秒在 1280x720 上跑 Yunet + MediaPipe，两个模型 × 8 线程
#   → 实测单进程吃 4.7 个核，任务管理器整机 100%，打字都卡。
#   ★ 而 ollama / llama-server 同时是 0%，说明问题从来不在大模型。
#
# 修法三条，缺一不可：
#   1) 限制 OpenCV 线程数 —— 检测是"每秒 3 次的小任务"，
#      不需要并行；1 个线程就够，单帧只多几毫秒。
#   2) 限制 ORT 的 intra_op 线程数 —— 同上，默认是核数。
#   3) 降检测频率 + 缩小输入尺寸 —— 720p 缩到 480p 检测，精度够、量减 60%。
#
# ★ 为什么可以直接砍：这套检测的用途是"有没有人在场 / 人在画面哪边"，
#   不是精确测量。3 fps + 480p 完全够用，原设定（720p/8线程）是浪费。
_OMP_ENV = os.environ.get("SHIQIAN_TORCH_THREADS")  # 兼容旧变量名，不再使用
CV_THREADS = int(os.environ.get("SHIQIAN_CV_THREADS",
                                str(max(1, min(2, (os.cpu_count() or 4) // 4)))))
cv2.setNumThreads(CV_THREADS)

# 检测用的最大宽度：720p -> 640 宽（约 0.5 倍像素）
DETECT_MAX_W = int(os.environ.get("SHIQIAN_DETECT_MAX_W", "640"))

STREAM_URL = os.environ.get("SHIQIAN_VISION_STREAM",
                            "http://192.168.123.164:8081/stream")
FALLBACK_URL = os.environ.get("SHIQIAN_VISION_FALLBACK",
                              "http://127.0.0.1:5011/video/frame.jpg")
MODEL_PATH = os.environ.get(
    "SHIQIAN_VISION_MODEL",
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "models", "yolov8n.onnx"))

PRESENT_ON = float(os.environ.get("SHIQIAN_PRESENT_ON", "2.0"))
PRESENT_OFF = float(os.environ.get("SHIQIAN_PRESENT_OFF", "4.0"))
# ★ 0.33 -> 0.5：每秒 3 次降到 2 次。找人不差这 0.17 秒，
#   但 CPU 直接省三分之一。
DETECT_EVERY = float(os.environ.get("SHIQIAN_DETECT_EVERY", "0.5"))

lock = threading.Lock()
_prev_gray = [None]
MOTION_ON = float(os.environ.get("SHIQIAN_MOTION_ON", "2.2"))
state = {
    "ok": False,
    "source": STREAM_URL,
    "fps_in": 0.0,
    "fps_det": 0.0,
    "last_frame_ms": None,
    "faces": [],
    "persons": [],
    "present": False,
    "present_since": None,
    "hit_since": None,
    "absent_since": time.time(),
    "first_meet": False,          # 本次运行第一次见到人
    "detector": "haar+hog",
    "error": "",
    "frames": 0,
    "motion": 0.0,          # 画面变化强度（0~255 的均值差）
    "moving": False,
    # ★ 目标方位（给"自动对准访客"用）
    #   bear_deg: 目标在画面里的水平方位，**0 = 正前方，正 = 目标偏左**。
    #   为什么是"-"：机器人 z 轴正方向是逆时针（左转），
    #   而图像 x 向右增大，所以目标在画面右侧时要发负角速度。
    #   直接给"图像偏移比例"（off），由调用方乘视场角，避免在这里硬编码 FOV。
    "target": None,         # {"x":中心x, "y":中心y, "off":-1~1, "w":宽, "h":高, "kind":"face|person"}
    "frame_wh": None,       # [宽,高]，用来换算角度
    "target_ts": 0.0,
    # ★ 检测线程心跳 + 错误。没有这两个字段时，"检测线程死了"和
    #   "检测线程正常但没检测到人"从外部**完全区分不出来** ——
    #   表现为相机画面永久定格，而 /state 一切正常。
    "detect_beat_ms": 0,
    "detect_error": "",
}

latest_jpeg = b""       # 原始帧
latest_annot = b""      # 画了框的帧
cond = threading.Condition()

# ---------------- 检测器 ----------------
# OpenCV 5 已经没有 CascadeClassifier / HOGDescriptor 了，改用 YuNet：
# 一个小到 230KB 的人脸检测 DNN，CPU 单帧 ~10ms，1~4 米正面/半侧脸都稳。
# 有 yolov8n.onnx 时再叠一层"人形"检测（cv2.dnn，模型没下到就跳过）。
def _ascii_path(path):
    """OpenCV 在 Windows 上读不了中文路径的 onnx —— 复制一份到临时目录。"""
    try:
        path.encode("ascii")
        return path
    except UnicodeEncodeError:
        import shutil
        import tempfile
        dst = os.path.join(tempfile.gettempdir(), "g1_vision_" + os.path.basename(path))
        if not os.path.exists(dst) or os.path.getmtime(dst) < os.path.getmtime(path):
            shutil.copy2(path, dst)
        return dst


YUNET_PATH = os.environ.get(
    "SHIQIAN_YUNET_MODEL",
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "models", "yunet.onnx"))

face_det = None
if os.path.exists(YUNET_PATH):
    try:
        face_det = cv2.FaceDetectorYN.create(_ascii_path(YUNET_PATH), "", (320, 320), 0.6, 0.3, 500)
    except Exception as e:  # noqa: BLE001
        state["error"] = f"YuNet 加载失败：{e}"

PERSON_PATH = os.environ.get(
    "SHIQIAN_PERSON_MODEL",
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "models", "person_mediapipe.onnx"))

class PersonORT:
    """
    MediaPipe 行人检测的 onnxruntime 版。
    OpenCV 5 的新 DNN 引擎解析不了这个 onnx，所以用 ORT 跑，
    预处理/后处理照抄 opencv_zoo 的 mp_persondet.py（anchors 直接复用它的表）。
    """

    def __init__(self, path, score_thr=0.35, nms_thr=0.3, top_k=5000):
        import onnxruntime as ort
        from mp_persondet import MPPersonDet
        # ★ 必须显式限线程。默认 intra_op = CPU 核数，
        #   8 核就是 8 条并行，这是 473% CPU 的主因之一。
        #   这个模型输入只有 224x224，1~2 线程足够，多开纯属浪费。
        so = ort.SessionOptions()
        so.intra_op_num_threads = CV_THREADS
        so.inter_op_num_threads = 1
        so.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
        self.sess = ort.InferenceSession(_ascii_path(path), sess_options=so,
                                         providers=["CPUExecutionProvider"])
        self.inp = self.sess.get_inputs()[0].name
        self.anchors = MPPersonDet._load_anchors(None)
        self.size = np.array([224, 224])
        self.score_thr, self.nms_thr, self.top_k = score_thr, nms_thr, top_k

    def infer(self, image):
        h, w = image.shape[:2]
        img = cv2.cvtColor(image, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
        img = (img - 0.5) * 2
        ratio = min(self.size[0] / img.shape[0], self.size[1] / img.shape[1])
        rh, rw = (np.array(img.shape[:2]) * ratio).astype(np.int32)
        img = cv2.resize(img, (rw, rh))
        pad_h, pad_w = self.size[0] - rh, self.size[1] - rw
        top, left = pad_h // 2, pad_w // 2
        img = cv2.copyMakeBorder(img, top, pad_h - top, left, pad_w - left,
                                 cv2.BORDER_CONSTANT, value=(0, 0, 0))
        blob = np.transpose(img, [2, 0, 1])[None].astype(np.float32)
        pad_bias = (np.array([left, top]) / ratio).astype(np.int32)
        outs = self.sess.run(None, {self.inp: blob})
        # ORT 的输出顺序和 cv2.dnn 相反：先 scores(1,N,1)，再 regressors(1,N,12)
        score_out, box_out = (outs[0], outs[1]) if outs[0].shape[-1] == 1 else (outs[1], outs[0])
        score = 1 / (1 + np.exp(-np.clip(score_out[0, :, 0], -30, 30)))
        box_delta = box_out[0, :, 0:4]
        cxy = box_delta[:, :2] / self.size
        wh = box_delta[:, 2:] / self.size
        scale = max(w, h)
        xy1 = (cxy - wh / 2 + self.anchors) * scale
        xy2 = (cxy + wh / 2 + self.anchors) * scale
        boxes = np.concatenate([xy1, xy2], axis=1) - [pad_bias[0], pad_bias[1], pad_bias[0], pad_bias[1]]
        keep = cv2.dnn.NMSBoxes(boxes.tolist(), score.tolist(), self.score_thr, self.nms_thr, top_k=self.top_k)
        if len(keep) == 0:
            return []
        return [[float(v) for v in boxes[i]] + [float(score[i])] for i in np.array(keep).flatten()]


person_det = None
if os.path.exists(PERSON_PATH):
    try:
        person_det = PersonORT(PERSON_PATH)
    except Exception as e:  # noqa: BLE001
        state["error"] = f"行人模型加载失败：{type(e).__name__}"
        print(f"[vision] 行人模型不可用（{type(e).__name__}: {e}），只用人脸", flush=True)

yolo = None
if os.path.exists(MODEL_PATH):
    try:
        yolo = cv2.dnn.readNetFromONNX(_ascii_path(MODEL_PATH))
    except Exception as e:  # noqa: BLE001
        state["error"] = f"YOLO 加载失败：{e}"

names = []
if face_det is not None:
    names.append("yunet")
if person_det is not None:
    names.append("mediapipe-person")
if yolo is not None:
    names.append("yolo")
state["detector"] = "+".join(names) if names else "none"


def detect(frame):
    """返回 (faces, persons)，坐标是原图尺度。"""
    h, w = frame.shape[:2]
    faces, persons = [], []
    if face_det is not None:
        face_det.setInputSize((w, h))
        _, res = face_det.detect(frame)
        if res is not None:
            for row in res:
                x, y, fw, fh = row[:4]
                faces.append([int(x), int(y), int(fw), int(fh)])
    if person_det is not None:
        for row in person_det.infer(frame):
            x1, y1, x2, y2 = row[:4]
            if x2 - x1 < 20 or y2 - y1 < 40:
                continue
            persons.append([int(x1), int(y1), int(x2 - x1), int(y2 - y1)])
    elif yolo is not None:
        persons = _yolo(frame)
    return faces, persons


def _pick_target(faces, persons, shape):
    """挑一个"主目标"，并算出它在画面里的水平偏移。

    返回 (target 或 None, [宽, 高])

    ★ 挑选规则：**人脸优先，其次人形**。
      理由是接待场景要"看着人说话" —— 对准脸比对准身体自然得多；
      而且人脸框的位置就是头的位置，机器人抬头/低头也更容易对。
      多个框时取**面积最大**的（最近的那个人），不是取第一个：
      画面边上常有路人，抓第一个会把机器人转向路人。

    `off` 的定义：
        off = (目标中心x / 画面宽) - 0.5     →  范围 -0.5 ~ +0.5
        0    = 正前方
        正   = 目标在画面**右**侧
        负   = 目标在画面**左**侧
      调用方乘上"水平视场角/2"就得到需要转的角度。
      不在这里直接给角度，是因为视场角取决于分辨率模式和裁切，
      写死一个数在换配置后会悄悄不准。
    """
    h, w = shape[0], shape[1]
    best = None
    best_area = -1
    for kind, boxes in (("face", faces), ("person", persons)):
        for (x, y, bw, bh) in boxes:
            bw, bh = float(bw), float(bh)
            if bw <= 1 or bh <= 1:
                continue
            area = bw * bh
            # 人脸优先级更高：同样面积也让人脸赢
            score = area * (2.0 if kind == "face" else 1.0)
            if score > best_area:
                best_area = score
                cx = x + bw / 2.0
                best = {
                    "x": int(x + bw / 2.0),
                    "y": int(y + bh / 2.0),
                    "off": round(cx / float(w) - 0.5, 4),
                    "w": int(bw), "h": int(bh),
                    "kind": kind,
                }
    return best, [int(w), int(h)]


def annotate(frame, faces, persons):
    for (x, y, w, h) in persons:
        cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 200, 120), 2)
        cv2.putText(frame, "person", (x + 4, max(14, y - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 120), 1, cv2.LINE_AA)
    for (x, y, w, h) in faces:
        cv2.rectangle(frame, (x, y), (x + w, y + h), (60, 120, 255), 2)
        cv2.putText(frame, "face", (x + 4, max(14, y - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (60, 120, 255), 1, cv2.LINE_AA)
    return frame


# ---------------- 取流 ----------------
def _opener():
    return urllib.request.build_opener(urllib.request.ProxyHandler({}))


def read_stream():
    """一直读 MJPEG，把最新帧放进 latest_jpeg。"""
    global latest_jpeg
    buf = b""
    while True:
        try:
            resp = _opener().open(STREAM_URL, timeout=6)
            with lock:
                state["source"] = STREAM_URL
                state["error"] = ""
            while True:
                chunk = resp.read(8192)
                if not chunk:
                    break
                buf += chunk
                while True:
                    s = buf.find(b"\xff\xd8")
                    e = buf.find(b"\xff\xd9", s + 2) if s >= 0 else -1
                    if s < 0 or e < 0:
                        if len(buf) > (4 << 20):
                            buf = buf[-1024:]
                        break
                    jpg = buf[s:e + 2]
                    buf = buf[e + 2:]
                    if len(jpg) < 800:
                        continue
                    with lock:
                        latest_jpeg = jpg
                        state["frames"] += 1
                        state["last_frame_ms"] = int(time.time() * 1000)
                    with cond:
                        cond.notify_all()
        except Exception as e:  # noqa: BLE001
            with lock:
                state["error"] = f"{type(e).__name__}: 取流失败"
            time.sleep(2)


def read_single():
    """没有 MJPEG 时的兜底：定时抓单帧。"""
    while True:
        time.sleep(0.5)
        with lock:
            if state["frames"] and time.time() - (state["last_frame_ms"] or 0) / 1000 < 2:
                continue
        try:
            data = _opener().open(FALLBACK_URL, timeout=4).read()
            if data[:2] == b"\xff\xd8":
                with lock:
                    latest_jpeg = data
                    state["frames"] += 1
                    state["last_frame_ms"] = int(time.time() * 1000)
                    state["source"] = FALLBACK_URL
                with cond:
                    cond.notify_all()
        except Exception:
            pass


# ---------------- 检测主循环 ----------------
def detect_loop():
    """解码 + 检测 + 画框，产出 latest_annot。

    ★★★ 2026-12-11 事故：这个线程**静默死掉**，界面相机画面定格在最后一帧。

    证据链（排查过程值得记住）：
      · 界面相机画面三帧字节完全相同（54203 B，md5 一样）
      · 上游相机直连 192.168.123.164:8081/stream → 4 帧 md5 全不同，**相机完全正常**
      · 视觉桥 /state：frames 一直涨（收流线程活着），但 fps_det 恒 41.5、motion 恒 0.65
      · 视觉桥进程 CPU 增量 **5 秒 0.00 秒** —— 完全没在算

    结论：收流线程活着，detect_loop 死了。`latest_annot` 永远停在最后一帧。

    ★ 根本原因：`while True` 循环体**没有外层 try**。
      `_pick_target` / `annotate` / `cv2.imencode` 任何一处抛异常，
      线程直接退出，而 HTTP 服务照常回 200、/state 照常返回旧值 ——
      外部完全看不出来。（和 nav 那条"后台线程死了外部看不出来"是同一个坑。）

    修法（三条都必须有，少一条就还会复发）：
      1. 循环体套 try/except，出错记进 state["detect_error"] 并继续下一轮
      2. 心跳 `detect_beat` 每轮刷新 —— "在跑"变成可观测状态
      3. 画不出框时**退回原始帧**（latest_jpeg），宁可没框也不要定格
    """
    global latest_annot
    last = 0.0
    fps_hist = deque(maxlen=20)
    while True:
        try:
            time.sleep(0.05)
            with lock:
                jpg = latest_jpeg
            if not jpg:
                time.sleep(0.2)
                continue
            now = time.time()
            if now - last < DETECT_EVERY:
                continue
            last = now

            with lock:
                state["detect_beat_ms"] = int(now * 1000)

            frame = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
            if frame is None:
                continue
            t0 = time.time()
            # ★ 检测用缩小的图，画框用原图。
            #   720p 检测是浪费 —— 这套检测只回答"有没有人在场、人在画面哪边"，
            #   640 宽足够，像素量少一半多。
            #   坐标必须按 same 比例放大回去，否则框会缩在左上角。
            full = frame
            h0, w0 = frame.shape[:2]
            if w0 > DETECT_MAX_W:
                k = DETECT_MAX_W / float(w0)
                frame = cv2.resize(frame, (DETECT_MAX_W, int(h0 * k)),
                                   interpolation=cv2.INTER_AREA)
            hd, wd = frame.shape[:2]
            sx, sy = (w0 / float(wd)), (h0 / float(hd))

            faces, persons = [], []
            try:
                faces, persons = detect(frame)
                # 检测坐标回到原图尺度
                if sx != 1.0 or sy != 1.0:
                    faces = [[f[0] * sx, f[1] * sy, f[2] * sx, f[3] * sy] + list(f[4:])
                             for f in faces]
                    persons = [[p[0] * sx, p[1] * sy, p[2] * sx, p[3] * sy] + list(p[4:])
                               for p in persons]
            except Exception as e:  # noqa: BLE001
                # 检测失败不影响出图：退回"没检测到"而不是整个线程退出
                with lock:
                    state["detect_error"] = f"检测失败：{type(e).__name__}: {e}"
                faces, persons = [], []
            dt = time.time() - t0
            fps_hist.append(1.0 / dt if dt > 0 else 0)

            # 运动量：120x68 灰度差，人走近/挥手都会触发，不依赖模型
            small = cv2.resize(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (120, 68))
            motion = 0.0
            if _prev_gray[0] is not None:
                motion = float(np.abs(small.astype(np.int16)
                                      - _prev_gray[0].astype(np.int16)).mean())
            _prev_gray[0] = small
            moving_now = motion > MOTION_ON

            # ★★ 2026-12-11 修正：`hit` 不能再算 "画面在动"。
            #   原来 hit = faces or persons or moving_now。
            #   现场后果：风吹、别人从远处走过、甚至机器人自己走动导致画面
            #   变化，都会被判成"有人在场" → 找人阶段被无故打断，
            #   机器人停在半路说"你好呀"，人还没过来。
            #   `moving` 仍然保留在 state 里给别的地方用，但不参与 present。
            hit = bool(faces or persons)
            # ★ 用原图尺寸算方位（off 是比例，和缩放无关，但 wh 要给前端画框）
            tgt, wh = _pick_target(faces, persons, full.shape)
            with lock:
                # ★ 原来这几行把 `state["motion_ts"]` 写在 lock **外面**，
                #   属于"同一份状态一半加锁一半不锁"，早晚出竞态。
                #   现在统一在锁内更新。
                if moving_now:
                    state["motion_ts"] = now
                moving = (now - state.get("motion_ts", 0)) < 2.5
                state["faces"] = faces
                state["persons"] = persons
                state["motion"] = round(motion, 2)
                state["moving"] = moving
                state["frame_wh"] = wh
                state["target"] = tgt
                state["target_ts"] = now if tgt else state.get("target_ts", 0)
                state["fps_det"] = round(sum(fps_hist) / len(fps_hist), 1)
                if hit:
                    state["absent_since"] = None
                    if not state["present"]:
                        if state.get("hit_since") is None:
                            state["hit_since"] = now
                        if now - state["hit_since"] >= PRESENT_ON:
                            state["present"] = True
                            state["present_since"] = state["hit_since"]
                            state["hit_since"] = None
                            if not state["first_meet"]:
                                state["first_meet"] = True
                else:
                    state["hit_since"] = None
                    if state["present"]:
                        if state["absent_since"] is None:
                            state["absent_since"] = now
                        elif now - state["absent_since"] >= PRESENT_OFF:
                            state["present"] = False
                            state["present_since"] = None
                            state["absent_since"] = now
                state["ok"] = True
                state["detect_error"] = ""

            # ★ 画框用**原图**（坐标已经放大回去了），别用缩小那张，
            #   否则前端看到的画面会变模糊、框还错位。
            #   JPEG 质量 80 -> 72：肉眼看不出差别，编码量省一截。
            # ★ 画框失败必须**退回原始帧**。否则 latest_annot 停在上一帧，
            #   画面就"定格"了 —— 用户看到的正是这个（三帧字节完全相同）。
            try:
                ok_enc, enc = cv2.imencode(
                    ".jpg", annotate(full.copy(), faces, persons),
                    [int(cv2.IMWRITE_JPEG_QUALITY), 72])
                latest_annot = enc.tobytes() if ok_enc else jpg
            except Exception as e:  # noqa: BLE001
                latest_annot = jpg          # 退回原始帧，绝不定格
                with lock:
                    state["detect_error"] = f"画框失败：{type(e).__name__}: {e}"

        except Exception as e:  # noqa: BLE001
            # ★ 最后一道保险：任何漏网的异常都不许杀死线程。
            #   没有这段，就是一个异常 = 相机永久定格，且外部毫无提示。
            with lock:
                state["detect_error"] = f"循环异常：{type(e).__name__}: {e}"
            time.sleep(0.5)


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        return

    def _json(self, obj, code=200):
        body = json.dumps(obj, ensure_ascii=False).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        p = self.path.split("?")[0]
        if p in ("/state", "/health"):
            with lock:
                now = time.time()
                d = dict(state)
                d["present_for"] = round(now - d["present_since"], 1) if d["present_since"] else 0
                d["last_frame_age_ms"] = (int(time.time() * 1000) - d["last_frame_ms"]
                                          if d["last_frame_ms"] else None)
                # ★ 检测心跳龄期。> 3000 ms 就说明 detect_loop 死了/卡住了，
                #   此时画面会**定格**在最后一帧，而收流计数照样在涨。
                #   这两个数是区分"线程死了"和"没人经过"的唯一依据。
                d["detect_age_ms"] = (int(time.time() * 1000) - d["detect_beat_ms"]
                                      if d.get("detect_beat_ms") else None)
                d["detect_alive"] = (d["detect_age_ms"] is not None
                                     and d["detect_age_ms"] < 3000)
            return self._json({"ok": True, "data": d})
        if p == "/snapshot.jpg":
            with lock:
                data = latest_annot or latest_jpeg
            if not data:
                return self._json({"ok": False, "msg": "暂无画面"}, 404)
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
            return
        if p == "/stream.mjpg":
            boundary = "vframe"
            self.send_response(200)
            self.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={boundary}")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            last = None
            try:
                while True:
                    with lock:
                        data = latest_annot
                    if not data or data is last:
                        with cond:
                            cond.wait(timeout=1.5)
                        with lock:
                            data = latest_annot
                    if not data or data is last:
                        continue
                    last = data
                    self.wfile.write(f"--{boundary}\r\nContent-Type: image/jpeg\r\n"
                                     f"Content-Length: {len(data)}\r\n\r\n".encode()
                                     + data + b"\r\n")
            except Exception:
                return
        return self._json({"ok": False, "msg": "not found"}, 404)


def main():
    print(f"[vision] stream={STREAM_URL} detector={state['detector']}", flush=True)
    threading.Thread(target=read_stream, name="reader", daemon=True).start()
    threading.Thread(target=read_single, name="fallback", daemon=True).start()
    threading.Thread(target=detect_loop, name="detect", daemon=True).start()
    ThreadingHTTPServer((HOST, PORT), Handler).serve_forever()


if __name__ == "__main__":
    main()
