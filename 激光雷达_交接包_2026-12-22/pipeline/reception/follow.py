# -*- coding: utf-8 -*-
"""跟我走：视觉闭环 + LocoClient 速度指令。

为什么不用 RL / WBC 也能"跟着人走"：
    跟随不是步态问题，是**感知 + 速度指令**问题。腿怎么迈由固件负责，
    我们只需要以 10 Hz 持续告诉它"往前 0.2 m/s、左转 0.1 rad/s"。
    这和"人拿遥控器推摇杆"在机器人看来没有区别——所以它稳。

控制律（P 控制 + 死区 + 限速）：

    横向偏差 bearing = (人脸中心x - 画面中心x) / 半宽      ∈ [-1, 1]
    距离 d ≈ 焦距 × 人脸真实宽度 / 人脸像素宽度

    wz = clamp(-k_wz · bearing, ±wz_max)          目标在左 → 左转
    vx = clamp( k_vx · (d - d_target), ±vx_max)   太远 → 前进，太近 → 后退
    |偏差| 落在死区里就不动，避免原地抖

丢目标超过 lost_timeout → 立即停车（不猜、不冲）。

用法：
    python -m pipeline.reception follow --cam 0                # 电脑摄像头试
    python -m pipeline.reception follow --cam http://192.168.123.164:8081/stream
    python -m pipeline.reception follow --cam 0 --dry-run      # 只算不发
"""
from __future__ import annotations

import math
import os
import time
from dataclasses import dataclass, field
from typing import Optional

import numpy as np

# 主控台自带的 YuNet 人脸模型（230 KB，1~4 米正面/半侧脸够用）
_YUNET_CANDIDATES = [
    r"C:/Users/<user>/Desktop/时迁主控台_1.1.0_便携版/shiqian_v9/models/yunet.onnx",
    r"D:/DATAWORK/G1/models/yunet.onnx",
]


@dataclass
class FollowCfg:
    cam: str = "0"
    width: int = 640
    height: int = 480
    target_dist: float = 1.6      # 想保持的距离（米）
    face_width_m: float = 0.15    # 人脸真实宽度（成人平均，用来估距）
    body_height_m: float = 1.70   # 人体真实高度（HOG 全身框估距用）
    hfov_deg: float = 70.0        # 摄像头水平视场角
    k_vx: float = 0.9
    k_wz: float = 2.2
    vx_max: float = 0.35          # m/s，超过这个速度在人群里不安全
    vx_min: float = 0.06          # 低于这个不发给机器人（避免嗡嗡抖）
    wz_max: float = 0.7           # rad/s
    wz_min: float = 0.06
    deadband_dist: float = 0.12   # 距离死区（米）
    deadband_wz: float = 0.05     # 角度死区（归一化）
    lost_timeout: float = 1.0     # 丢目标多久后停车
    max_tilt_deg: float = 20.0
    loop_hz: float = 10.0
    show: bool = True
    record: str = ""              # 录像路径（mp4），空 = 不录


class Detector:
    """三级降级：YuNet 人脸 → Haar 人脸 → HOG 全身。

    实测（本机 opencv 4.10 / 5.0）：主控台自带的 yunet.onnx 是 pytorch 导出的，
    OpenCV 的 ONNX importer 读不了（不是文件坏了，是算子/IR 版本不兼容），
    所以默认会落到 Haar——它不需要任何模型文件，1~3 米正面脸够用。
    想要更稳，装一个能读的 yunet.onnx 放进 models/ 即可自动启用。
    """

    def __init__(self, size=(640, 480), prefer: str = "auto", log=print):
        import cv2
        self.cv2 = cv2
        self.kind = "none"
        self._d = None
        self._hog = None
        order = [prefer] if prefer != "auto" else ["yunet", "haar", "hog"]
        for k in order:
            if k == "yunet" and self._try_yunet(size, log):
                return
            if k == "haar" and self._try_haar(log):
                return
            if k == "hog" and self._try_hog(log):
                return
        log("检测器：无（画面只会显示，不会跟随）")

    def _try_yunet(self, size, log) -> bool:
        from cv2 import FaceDetectorYN
        path = next((p for p in _YUNET_CANDIDATES if os.path.exists(p)), None)
        if not path:
            return False
        try:
            self._d = FaceDetectorYN.create(path, "", size, 0.6, 0.3, 5000)
            self._d.setInputSize(size)
            self.kind = "yunet"
            log(f"检测器：YuNet 人脸（{os.path.basename(path)}）")
            return True
        except Exception as e:  # noqa: BLE001
            log(f"YuNet 不可用（{str(e).splitlines()[0][:60]}…）→ 换 Haar")
            return False

    def _try_haar(self, log) -> bool:
        try:
            xml = os.path.join(self.cv2.data.haarcascades,
                               "haarcascade_frontalface_alt2.xml")
            if not os.path.exists(xml):
                xml = os.path.join(self.cv2.data.haarcascades,
                                   "haarcascade_frontalface_default.xml")
            c = self.cv2.CascadeClassifier(xml)
            if c.empty():
                return False
            self._d = c
            self.kind = "haar"
            log("检测器：Haar 人脸（无需模型文件，1~3 米正面最稳）")
            return True
        except Exception:  # noqa: BLE001
            return False

    def _try_hog(self, log) -> bool:
        try:
            hog = self.cv2.HOGDescriptor()
            hog.setSVMDetector(self.cv2.HOGDescriptor_getDefaultPeopleDetector())
            self._hog = hog
            self.kind = "hog"
            log("检测器：HOG 全身（慢，但估距比人脸准；建议 --detector hog --no-show）")
            return True
        except Exception:  # noqa: BLE001
            return False

    def detect(self, frame) -> Optional[dict]:
        """返回最大目标的 {cx,cy,w,h,score,metric}；metric=face|body。"""
        cv2 = self.cv2
        if self.kind == "yunet":
            h, w = frame.shape[:2]
            self._d.setInputSize((w, h))
            _, faces = self._d.detect(frame)
            if faces is None or len(faces) == 0:
                return None
            f = max(faces, key=lambda r: r[2] * r[3])
            x, y, fw, fh = (float(v) for v in f[:4])
            return {"cx": x + fw / 2, "cy": y + fh / 2, "w": fw, "h": fh,
                    "score": float(f[-1]), "metric": "face"}
        if self.kind == "haar":
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            gray = cv2.equalizeHist(gray)
            rects = self._d.detectMultiScale(gray, 1.15, 5, minSize=(60, 60))
            if len(rects) == 0:
                return None
            x, y, fw, fh = max(rects, key=lambda r: r[2] * r[3])
            return {"cx": x + fw / 2, "cy": y + fh / 2, "w": float(fw), "h": float(fh),
                    "score": 1.0, "metric": "face"}
        if self.kind == "hog":
            small = cv2.resize(frame, None, fx=0.5, fy=0.5)
            rects, weights = self._hog.detectMultiScale(small, winStride=(8, 8), padding=(8, 8))
            if len(rects) == 0:
                return None
            k = int(weights.argmax())
            x, y, bw, bh = (float(v) * 2 for v in rects[k])
            return {"cx": x + bw / 2, "cy": y + bh / 2, "w": bw, "h": bh,
                    "score": float(weights[k]), "metric": "body"}
        return None


class FollowController:
    """纯数学，不碰硬件——可以在没有机器人、没有摄像头时单测。"""

    def __init__(self, cfg: FollowCfg, frame_w: int = 640):
        self.cfg = cfg
        self.frame_w = frame_w
        self.focal = (frame_w / 2.0) / math.tan(math.radians(cfg.hfov_deg) / 2.0)

    def distance(self, t: dict) -> float:
        if t.get("metric") == "body":
            return self.focal * self.cfg.body_height_m / max(1.0, t["h"])
        return self.focal * self.cfg.face_width_m / max(1.0, t["w"])

    def step(self, t: Optional[dict]) -> dict:
        c = self.cfg
        if t is None:
            return {"vx": 0.0, "wz": 0.0, "dist": 0.0, "bearing": 0.0, "seen": False}
        bearing = (t["cx"] - self.frame_w / 2.0) / (self.frame_w / 2.0)
        dist = self.distance(t)

        vx = 0.0
        err = dist - c.target_dist
        if abs(err) > c.deadband_dist:
            vx = float(np.clip(c.k_vx * err, -c.vx_max, c.vx_max))
            if abs(vx) < c.vx_min:
                vx = math.copysign(c.vx_min, vx)

        wz = 0.0
        if abs(bearing) > c.deadband_wz:
            wz = float(np.clip(-c.k_wz * bearing, -c.wz_max, c.wz_max))

        return {"vx": vx, "wz": wz, "dist": dist, "bearing": bearing,
                "seen": True, "score": t.get("score", 1.0)}


class FollowRunner:
    def __init__(self, cfg: FollowCfg, robot=None, dry_run: bool = False,
                 detector: str = "auto", log=print):
        self.cfg = cfg
        self.robot = robot
        self.dry_run = dry_run
        self.detector = detector
        self.log = log
        self.ctrl = FollowController(cfg, cfg.width)
        self._stop = False

    # ------------------------------------------------------------ 摄像头
    def _open(self):
        import cv2
        src = self.cfg.cam
        cap_src = int(src) if str(src).isdigit() else src
        cap = cv2.VideoCapture(cap_src)
        if not cap.isOpened():
            raise RuntimeError(
                f"打不开视频源 {src!r}。\n"
                "· 电脑摄像头：--cam 0\n"
                "· 机器人机载：--cam http://192.168.123.164:8081/stream\n"
                "· 本地文件：--cam D:/xxx.mp4")
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.cfg.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.cfg.height)
        return cap

    def run(self) -> None:
        import cv2
        cap = self._open()
        det = Detector((self.cfg.width, self.cfg.height), prefer=self.detector, log=self.log)
        writer = None
        last_seen = 0.0
        period = 1.0 / self.cfg.loop_hz
        self.log(f"跟随开始：目标距离 {self.cfg.target_dist:.1f} m，"
                 f"最高 {self.cfg.vx_max:.2f} m/s（空格停，q 退出）")
        try:
            while not self._stop:
                t0 = time.time()
                ok, frame = cap.read()
                if not ok:
                    self.log("视频流结束/丢帧，停止")
                    break
                if frame.shape[1] != self.cfg.width:
                    self.ctrl.frame_w = frame.shape[1]

                d = det.detect(frame)
                cmd = self.ctrl.step(d)
                if cmd["seen"]:
                    last_seen = t0
                lost = cmd["seen"] is False and (t0 - last_seen) > self.cfg.lost_timeout

                if lost:
                    cmd["vx"] = cmd["wz"] = 0.0
                    if not getattr(self, "_lost_logged", False):
                        self.log("⚠ 目标丢失 → 停车")
                        self._lost_logged = True
                else:
                    self._lost_logged = False

                self._apply(cmd)
                self._draw(frame, d, cmd, lost, det.kind)

                if self.cfg.record:
                    if writer is None:
                        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
                        writer = cv2.VideoWriter(self.cfg.record, fourcc, 20.0,
                                                 (frame.shape[1], frame.shape[0]))
                    writer.write(frame)
                if self.cfg.show:
                    cv2.imshow("follow (space=stop, q=quit)", frame)
                    k = cv2.waitKey(1) & 0xFF
                    if k == ord("q"):
                        break
                    if k == ord(" "):
                        self.log("手动停止")
                        break

                dt = period - (time.time() - t0)
                if dt > 0:
                    time.sleep(dt)
        finally:
            self.stop()
            cap.release()
            if writer is not None:
                writer.release()
            if self.cfg.show:
                cv2.destroyAllWindows()

    def stop(self) -> None:
        self._stop = True
        if self.robot is not None:
            try:
                self.robot.stop_walk()
            except Exception:  # noqa: BLE001
                pass

    # ------------------------------------------------------------ 下发
    def _apply(self, cmd: dict) -> None:
        vx, wz = cmd["vx"], cmd["wz"]
        if self.dry_run or self.robot is None:
            print(f"\r[dry] vx={vx:+.2f} wz={wz:+.2f} "
                  f"dist={cmd['dist']:.2f}m bearing={cmd['bearing']:+.2f}   ", end="", flush=True)
            return
        ok, msg = self.robot.safety_check()
        if not ok:
            self.log(f"⛔ {msg} → 停车")
            self.robot.stop_walk()
            self._stop = True
            return
        if vx == 0.0 and wz == 0.0:
            self.robot.stop_walk()
        else:
            self.robot.walk(vx, 0.0, wz, duration=0.4, stop_after=False)

    def _draw(self, frame, d, cmd, lost, det_kind: str = "") -> None:
        import cv2
        h, w = frame.shape[:2]
        cv2.line(frame, (w // 2, 0), (w // 2, h), (60, 60, 60), 1)
        if d is not None:
            x1, y1 = int(d["cx"] - d["w"] / 2), int(d["cy"] - d["h"] / 2)
            x2, y2 = int(d["cx"] + d["w"] / 2), int(d["cy"] + d["h"] / 2)
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 200, 255), 2)
        color = (0, 0, 255) if lost else (0, 255, 0)
        txt = (f"{'LOST' if lost else 'TRACK'}  d={cmd['dist']:.2f}m  "
               f"vx={cmd['vx']:+.2f}  wz={cmd['wz']:+.2f}")
        cv2.putText(frame, txt, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
        cv2.putText(frame, f"target {self.cfg.target_dist:.1f}m  [{det_kind}]",
                    (8, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
