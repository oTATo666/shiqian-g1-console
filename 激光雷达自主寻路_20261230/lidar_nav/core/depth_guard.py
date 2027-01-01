# -*- coding: utf-8 -*-
"""头部深度相机避障守卫（2026-12-30 新增 · 用户第 45 条）

痛点
----
激光雷达（MID-360）装在机身上方 2D 平面扫描 + 高度带切片，能看见「有东西」，
但**分不清"前面是坑"还是"前面是平地"**（坑边没有回波、地面回波被高度带切掉），
也分不清「栏杆/桌子腿（该绕着走）」和「台阶/门槛（上不去、会被绊倒）」。
用户要求：把头部深度相机加进避障，做「别掉坑、别硬越障」。

本模块（纯 CPU，numpy + cv2，无 pyrealsense2 依赖）
--------------------------------------------------
输入一帧 D435i 深度（uint16，毫米，640x480）+ 内参，输出安全判断：

    ① 前方坑洞 (pit)   ：近处有地面、再往前突然「更远/没回波」且落点低于地面
                           → 前方有坑/台阶下降 → 停（可绕）
    ② 前方台阶/障碍 (step)：近处地面之上出现「竖直面/凸起」，高度 > 0.09 m
                           → 台阶、门槛、栏杆、桌沿 → 停（激光雷达通常能绕，这里兜底）
    ③ 正前方净空 (clear) ：正前方 1.3 m 内最近障碍距离 < 0.30 m → 停
    ④ 盲区 (blind)      ：深度图有效像素比例 < 3% 或整帧无效 → 「看不见」= 停
                           （与安全锁 ④「断流就停」同一原则）

输出 dict（runner 每拍读一次，纯数据，无副作用）：
    {"ok": True/False, "why": "...", "pit": bool, "step": bool, "clear": bool,
     "blind": bool, "d_pit": float|None, "d_step": float|None, "d_front": float|None,
     "ground_z": float, "ground_tilt": float, "h_med": float, "valid_pct": float}

相机装法（可调，默认值见 DEFAULTS）
    · 相机水平朝前，光轴高 0.70 m（G1 头部 D435i 安装高度实测 ~0.7 m，可改）
    · 向下俯仰 pitch 12°（看到前方 0.6~2.5 m 地面）
    · 水平 FOV 87°（D435i 标称 87x58，分辨率按内参标定更准）
    · 深度与彩色对齐（pyrealsense2 align），像素即彩色像素

安全哲学：**「看不见」= 停**；宁可停在原地等人/等相机出图，绝不盲走。
不进 Damp、不发任何运动指令（纯只读模块）。
"""
from __future__ import annotations

import math
import threading
import time

import numpy as np

# ---------------- 默认安装参数（都可被构造参数覆盖） ----------------
DEFAULTS = dict(
    cam_h=0.70,            # 相机离地高度 m
    cam_pitch_deg=12.0,    # 向下俯仰（正=向下）
    fov_h_deg=87.0,        # 水平视场
    fov_v_deg=58.0,        # 垂直视场
    # 检测阈值
    pit_depth_m=0.12,      # 比地面低超过这么多 → 判坑/下降
    step_h_m=0.09,         # 比地面高超过这么多 → 判台阶/障碍
    front_stop_m=0.45,     # 正前方最近障碍 < 这个 → 停（机身半径 ~0.25 + 余量）
    pit_zone=(0.45, 2.05),  # 坑检测的纵向范围（离机器人多少 m）
    step_zone=(0.28, 1.60),  # 台阶/障碍检测范围
    blind_valid_pct=3.0,   # 有效像素 < 3% → 判「看不见」
    frame_timeout_ms=1500,  # 深度帧超过这么旧 → 判「看不见」（相机线程挂了/掉线 = 停）
    roi=(0.25, 0.75),      # 只看画面中间 50% 宽（左右各 25% 裁掉，省算力也避边角）
    roi_y=(0.14, 0.98),    # 纵向范围：要含近处地面（俯视 12° 时 y>0.82 才是 1.15 m 以内的地）
)


class DepthGuard:
    """深度图 → 安全判断。线程安全：set_frame() 由相机线程调用，check() 由主循环调用。"""

    def __init__(self, cfg: dict | None = None, hw: int = 480, ww: int = 640,
                 fx: float | None = None, fy: float | None = None):
        c = dict(DEFAULTS)
        if cfg:
            c.update({k: v for k, v in cfg.items() if v is not None})
        self.cfg = c
        self.w = int(ww)
        self.h = int(hw)
        # 无内参时按 FOV 反推（D435i @640x480：fx≈fx_cx≈ 640/(2*tan(87/2))≈ 640/1.90 ≈ 337）
        self.fx = float(fx) if fx else self.w / (2.0 * math.tan(math.radians(c["fov_h_deg"]) / 2.0))
        self.fy = float(fy) if fy else self.h / (2.0 * math.tan(math.radians(c["fov_v_deg"]) / 2.0))
        self.cx = self.w / 2.0
        self.cy = self.h / 2.0
        self._lock = threading.RLock()
        self._depth = None          # uint16 mm
        self._t = 0.0
        self._ver = 0
        self._last = None           # 上次结果
        self._ana_ver = -1          # 上次分析的帧版本（帧没变就不重算）
        self._ground = None         # 地面模型缓存

    # ---------------- 输入 ----------------
    def set_frame(self, depth_mm, t=None):
        """相机线程喂一帧 uint16 毫米深度（H×W）。"""
        if depth_mm is None:
            return
        d = np.asarray(depth_mm)
        if d.ndim != 2:
            return
        with self._lock:
            self._depth = d
            self._t = float(t if t is not None else time.time())
            self._ver += 1

    def age_ms(self):
        with self._lock:
            if self._t <= 0:
                return None
            return (time.time() - self._t) * 1000.0

    def has_frame(self):
        with self._lock:
            return self._depth is not None

    # ---------------- 坐标换算 ----------------
    def _cam_to_robot(self, xc, yc, zc):
        """相机系（x 右 y 下 z 前，OpenCV/RealSense 约定）→ 机器系（x 前 y 左 z 上）。"""
        c = self.cfg
        # RealSense 光学系: x 右, y 下, z 前。先转成 前-左-上（右手）:
        #   x_f = zc, y_l = -xc, z_u = -yc
        xf = zc
        yl = -xc
        zu = -yc
        # 俯仰（向下为正）：绕 y 轴转，x 前 z 上
        p = math.radians(c["cam_pitch_deg"])
        cp, sp = math.cos(p), math.sin(p)
        xr = xf * cp + zu * sp
        zr = -xf * sp + zu * cp
        return xr, yl, zr

    # ---------------- 核心：一帧 → 判断 ----------------
    def check(self):
        """读最新帧做检测，返回 dict。

        没帧 → ok=False 且 blind=True（「看不见」由上层决定拦不拦）。
        帧版本没变（相机线程还没出新帧）→ 直接返回上次结果，省 CPU。
        """
        with self._lock:
            if self._depth is None:
                res = self._empty_result(blind=True, why="深度相机无帧")
                self._last = res
                return res
            ver = self._ver
            age = self.age_ms()
            stale = (age is not None and age > self.cfg["frame_timeout_ms"])
            if stale:
                r = self._empty_result(blind=True, why=f"深度帧过期（{age:.0f}ms 无新帧）")
                r["ver"] = ver
                r["age_ms"] = age
                self._last = r
                return r
            if (self._ana_ver == ver and self._last is not None
                    and self._last.get("ver") == ver):
                self._last["age_ms"] = age
                return self._last
            d = self._depth.copy()
        try:
            res = self._analyze(d)
        except Exception as e:  # noqa: BLE001
            res = self._empty_result(blind=True, why=f"深度检测异常: {type(e).__name__}: {e}")
        res["ver"] = ver
        res["age_ms"] = self.age_ms()
        self._ana_ver = ver
        self._last = res
        return res

    def _empty_result(self, blind=False, why=""):
        return dict(ok=not blind, why=why, pit=False, step=False, clear=False,
                    blind=bool(blind), d_pit=None, d_step=None, d_front=None,
                    ground_z=0.0, ground_tilt=0.0, h_med=0.0, valid_pct=0.0,
                    ver=self._ver, age_ms=self.age_ms())

    def _analyze(self, depth_mm):
        c = self.cfg
        h, w = depth_mm.shape
        z = depth_mm.astype(np.float32) * 0.001
        valid = (depth_mm > 0) & (z > 0.12) & (z < 6.0)
        valid_pct = float(valid.mean() * 100.0)
        if valid_pct < c["blind_valid_pct"]:
            r = self._empty_result(blind=True, why=f"深度图几乎无有效点({valid_pct:.1f}%)")
            r["valid_pct"] = valid_pct
            return r

        # ROI：中间 50% 宽 + 纵向 14%~98%
        # （俯视 12° + 58° 垂直视场：y>0.82 才是 1.15 m 以内的近地面，坑检测必须看近处）
        x0 = int(w * c["roi"][0])
        x1 = int(w * c["roi"][1])
        y0 = int(h * c["roi_y"][0])
        y1 = int(h * c["roi_y"][1])
        zs = z[y0:y1, x0:x1]
        vs = valid[y0:y1, x0:x1]
        hs, ws = zs.shape
        if hs < 4 or ws < 4:
            return self._empty_result(blind=True, why="深度 ROI 太小")

        # 像素 → 相机系
        yy, xx = np.mgrid[0:hs, 0:ws]
        xx = xx.astype(np.float32) + x0
        yy = yy.astype(np.float32) + y0
        zc = zs
        xc = (xx - self.cx) * zc / self.fx
        yc = (yy - self.cy) * zc / self.fy
        # → 机器系（x 前 y 左 z 上）
        xr, yl, zu = self._cam_to_robot(xc, yc, zc)
        xr = xr + 0.0
        # 机器系下：地面在 z≈-cam_h
        gz = -c["cam_h"]

        # ---- 地面检测：取画面下半部（近处、正下方）的点做 robust 地面高度 ----
        # 用纵向中位：按 x（前向距离）分 4 个带，每带取 z 的 15 分位（地面回波最低）
        sel = vs & (xr > 0.15) & (xr < 3.5)
        if sel.sum() < 50:
            r = self._empty_result(blind=True, why="深度图前方有效点太少")
            r["valid_pct"] = valid_pct
            return r
        xs = xr[sel]
        zss = zu[sel]
        # 地面高度估计：所有点里「低」的那部分的中位（地面回波通常最低）
        # 取 z 的 15% 分位作为地面近似，再用 ±0.25 m 内的点求中位（robust）
        z15 = float(np.percentile(zss, 15))
        near_g = zss[np.abs(zss - z15) < 0.25]
        ground_z = float(np.median(near_g)) if near_g.size > 10 else z15
        # 地面倾角（前后 z 的线性趋势 → 近似坡度），并做平面拟合校正
        #   z_ground(x) = ginter + tilt * x   → hgt = zu - z_ground(xr)
        gsel = sel & (np.abs(zu - ground_z) < 0.06)
        ground_tilt = 0.0
        ginter = ground_z
        if gsel.sum() > 30:
            gx_s = xr[gsel]
            if float(np.ptp(gx_s)) > 0.25:
                try:
                    import warnings
                    with warnings.catch_warnings():
                        warnings.simplefilter("ignore")
                        k = float(np.polyfit(gx_s, zu[gsel], 1)[0])
                    if math.isfinite(k) and abs(k) < 0.8:   # 坡度 > 38° 不当地面
                        ground_tilt = k
                        ginter = float(np.median(zu[gsel] - k * gx_s))
                except Exception:
                    ground_tilt = 0.0
                    ginter = ground_z
        ground_z = ginter

        # 高度（相对地面，含坡度校正）
        hgt = zu - (ground_z + ground_tilt * xr)

        # ---- ① 前方净空：正前方 |y|<0.30 m、x∈(0.15,1.3) 最近点 ----
        fsel = sel & (np.abs(yl) < 0.30) & (xr > 0.12) & (xr < 1.30)
        if fsel.sum() > 0:
            # 排除地面点（高度 < 0.04 算地面）
            ob = fsel & (hgt > 0.05)
            d_front = float(np.min(xr[ob])) if ob.sum() > 0 else None
        else:
            d_front = None

        # ---- ② 台阶/障碍：机器人前方窄带里「高出地面 > step_h」的竖直结构 ----
        ssel = sel & (xr > c["step_zone"][0]) & (xr < c["step_zone"][1]) & (np.abs(yl) < 0.45)
        sh = hgt[ssel]
        step = False
        d_step = None
        if sh.size > 30:
            # 竖直面的判据：高度在 [step_h, 0.8] 且点比较密（不是地面噪点）
            hi = (sh > c["step_h_m"]) & (sh < 0.9)
            if hi.sum() >= 25:   # 至少 25 个像素高——防单个噪点误报
                step = True
                d_step = float(np.percentile(xr[ssel][hi], 10))

        # ---- ③ 坑洞：近处有地面、更远处「突然没有地面回波」或「地面掉下去」 ----
        psel = sel & (xr > c["pit_zone"][0]) & (xr < c["pit_zone"][1]) & (np.abs(yl) < 0.45)
        pit = False
        d_pit = None
        if psel.sum() > 60:
            # 按前向距离分 6 格，看「地面点占比」与「地面高度」随距离的变化
            xs_p = xr[psel]
            hs_p = hgt[psel]
            edges = np.linspace(c["pit_zone"][0], c["pit_zone"][1], 7)
            frac = []
            zmed = []
            for i in range(6):
                m = (xs_p >= edges[i]) & (xs_p < edges[i + 1])
                if m.sum() < 8:
                    frac.append(None)
                    zmed.append(None)
                    continue
                hh = hs_p[m]
                frac.append(float((np.abs(hh) < 0.05).mean()))   # 地面点占比
                zmed.append(float(np.median(hh)))
            # 条件：近 2 格有地面（frac>=0.3），远 2 格地面几乎没了（frac<0.12）或地面明显更低（< -pit_depth）
            near_ok = [f for f in frac[:2] if f is not None and f >= 0.30]
            far_none = [f for f in frac[4:6] if f is None or f < 0.12]
            far_low = [z for z in zmed[4:6] if z is not None and z < -c["pit_depth_m"]]
            if near_ok and (len(far_none) + len(far_low)) >= 2:
                # 再确认：远处是不是「完全无回波 / 掉下去」而非被障碍挡住（有高障碍就不算坑）
                far_hi = []
                for i in (4, 5):
                    m = (xs_p >= edges[i]) & (xs_p < edges[i + 1])
                    if m.sum():
                        far_hi.append(float((hs_p[m] > 0.15).mean()))
                if not far_hi or max(far_hi) < 0.25:
                    pit = True
                    # 坑沿：从近到远第一个「地面没了 / 明显更低」的格子起点
                    d_pit = None
                    i_pit = 4
                    for i in range(2, 6):
                        if (frac[i] is not None and frac[i] < 0.12) or \
                           (zmed[i] is not None and zmed[i] < -c["pit_depth_m"]):
                            d_pit = float(edges[i])
                            i_pit = i
                            break
                    if d_pit is None:
                        d_pit = float(edges[4])
                    # 坑沿估计取「最后一个好格的起点」（≤ 真实坑沿；保守不夸张）
                    d_pit = round(float(edges[max(0, min(i_pit - 1, 5))]), 3)

        # ---- 汇总 ----
        clear = (d_front is not None and d_front < c["front_stop_m"])
        why = []
        if pit:
            why.append(f"前方疑似坑/下降（~{d_pit:.2f}m 处地面消失）")
        if step:
            why.append(f"前方台阶/障碍（~{d_step:.2f}m）")
        if clear:
            why.append(f"正前方障碍 {d_front:.2f}m < {c['front_stop_m']:.2f}m")
        ok = not (pit or step or clear)
        return dict(ok=ok, why="；".join(why), pit=pit, step=step, clear=clear,
                    blind=False, d_pit=d_pit, d_step=d_step, d_front=d_front,
                    ground_z=round(ground_z, 3), ground_tilt=round(ground_tilt, 3),
                    h_med=round(float(np.median(hgt)), 3),
                    valid_pct=round(valid_pct, 1))

    def last(self):
        return self._last or self._empty_result(blind=True, why="尚未检测")

    def snapshot(self):
        return self.last()


# ---------------- 相机线程（可选：直接读 D435i，或从外部喂帧） ----------------
class DepthCam(threading.Thread):
    """后台线程读 RealSense D435i 深度（+彩色对齐），喂给 DepthGuard。

    与 lite3_cam 的 RsCam 互斥：同一时间只能有一个进程打开相机。
    本线程只做「打开 → 读深度 → 喂 guard」，不显示，不做检测。
    打不开/掉线：error 置文字，不抛异常，由上层按「看不见 = 停」处理。
    """

    def __init__(self, guard: DepthGuard, w=640, h=480, fps=15):
        super().__init__(daemon=True, name="depth-cam")
        self.guard = guard
        self.w, self.h, self.fps = int(w), int(h), int(fps)
        self.running = True
        self.error = ""
        self.frames = 0
        self.fps_now = 0.0
        self._t_last = 0.0
        self._n = 0
        self._fps_t = time.time()

    def run(self):
        try:
            import pyrealsense2 as rs
        except Exception as e:  # noqa: BLE001
            self.error = f"缺少 pyrealsense2: {e}"
            return
        pipe = rs.pipeline()
        cfg = rs.config()
        try:
            cfg.enable_stream(rs.stream.depth, self.w, self.h, rs.format.z16, self.fps)
            cfg.enable_stream(rs.stream.color, self.w, self.h, rs.format.bgr8, self.fps)
            pipe.start(cfg)
        except Exception as e:  # noqa: BLE001
            self.error = f"D435i 启动失败: {e}"
            return
        self._boot = time.time()
        align = rs.align(rs.stream.color)
        try:
            while self.running:
                try:
                    fs = pipe.wait_for_frames(500)
                except Exception:
                    if not self.frames and time.time() - self._boot > 8.0:
                        self.error = "D435i 8s 无帧"
                        break
                    continue
                try:
                    fs = align.process(fs)
                    d = fs.get_depth_frame()
                    if not d:
                        continue
                    arr = np.asanyarray(d.get_data())
                    self.guard.set_frame(arr, time.time())
                    self.frames += 1
                    self._n += 1
                    self._t_last = time.time()
                    dt = time.time() - self._fps_t
                    if dt >= 0.5:
                        self.fps_now = self._n / dt
                        self._n = 0
                        self._fps_t = time.time()
                except Exception:
                    continue
        except Exception as e:  # noqa: BLE001
            self.error = f"深度线程异常: {e}"
        finally:
            try:
                pipe.stop()
            except Exception:
                pass

    def stop(self):
        self.running = False

    def status(self):
        return dict(error=self.error, frames=self.frames, fps=round(self.fps_now, 1),
                    age_ms=(None if not self._t_last else round((time.time() - self._t_last) * 1000, 0)))


def list_depth_cams():
    """列出本机 RealSense 设备名（不打开流）：['Intel RealSense D435I']；没装库→['!pyrealsense2']。"""
    try:
        import pyrealsense2 as rs
    except Exception:  # noqa: BLE001
        return ["!pyrealsense2"]
    out = []
    try:
        ctx = rs.context()
        for dev in ctx.query_devices():
            try:
                out.append(dev.get_info(rs.camera_info.name))
            except Exception:  # noqa: BLE001
                out.append("RealSense")
    except Exception:  # noqa: BLE001
        pass
    return out


class HttpDepthCam(threading.Thread):
    """备用深度来源（2026-12-30）：从 HTTP 端点取「原始深度」。

    约定（给「相机在机器人侧 / 另一台工控读 D435i」用的最小桥）：
      GET <url>?w=640&h=480  →  响应体 = 小端 uint16 毫米深度（640*480*2 字节），
      或 JSON {"w":640,"h":480,"depth_b64":"..."}；响应头 X-Depth-Format: z16le。
    没有这个端点时状态里给错误提示，上层按「深度看不见 = 停」处理。
    """

    def __init__(self, guard: DepthGuard, url: str, w=640, h=480, fps=10,
                 timeout=1.5, hz=8.0):
        super().__init__(daemon=True, name="depth-http")
        self.guard = guard
        self.url = str(url)
        self.w, self.h, self.fps = int(w), int(h), int(fps)
        self.timeout = float(timeout)
        self.hz = float(hz)
        self.running = True
        self.error = ""
        self.frames = 0
        self.fps_now = 0.0
        self._t_last = 0.0
        self._n = 0
        self._fps_t = time.time()

    def run(self):
        import urllib.request
        # 直连：不读系统代理（Clash 等代理会拦 192.168.123.x / 127.0.0.1）
        opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        sep = "&" if "?" in self.url else "?"
        url = f"{self.url}{sep}w={self.w}&h={self.h}"
        nbytes = self.w * self.h * 2
        while self.running:
            t0 = time.time()
            try:
                with opener.open(url, timeout=self.timeout) as r:
                    body = r.read(nbytes + 4096)
                    ctype = (r.headers.get("Content-Type") or "").lower()
                arr = None
                if "json" in ctype or body[:1] == b"{":
                    import base64
                    import json as _json
                    j = _json.loads(body.decode("utf-8", "replace"))
                    raw = base64.b64decode(j["depth_b64"])
                    ww, hh = int(j.get("w", self.w)), int(j.get("h", self.h))
                    arr = np.frombuffer(raw, dtype="<u2").reshape(hh, ww).copy()
                else:
                    arr = np.frombuffer(body[:nbytes], dtype="<u2").reshape(self.h, self.w).copy()
                self.guard.set_frame(arr, time.time())
                self.frames += 1
                self._n += 1
                self._t_last = time.time()
                if not self.error and (time.time() - self._fps_t) >= 1.0:
                    self.error = ""
                self.error = ""
            except Exception as e:  # noqa: BLE001
                self.error = f"深度 HTTP 取帧失败: {type(e).__name__}: {e}"
            dt = time.time() - self._fps_t
            if dt >= 0.5:
                self.fps_now = self._n / dt
                self._n = 0
                self._fps_t = time.time()
            time.sleep(max(0.0, 1.0 / max(1.0, self.hz) - (time.time() - t0)))

    def stop(self):
        self.running = False

    def status(self):
        return dict(error=self.error, frames=self.frames, fps=round(self.fps_now, 1),
                    age_ms=(None if not self._t_last else round((time.time() - self._t_last) * 1000, 0)))


# ---------------- 独立小工具：合成深度图（测试/演示；不接相机也能验证算法） ----------------
def synth_depth(kind="flat", w=640, h=480, cfg=None):
    """合成一张透视深度（uint16 mm）：flat / pit / step / wall / empty。

    相机装在 (0,0,cam_h) 俯视 pitch，地面 z=0：
      pit  = 前方 1.0~2.2 m、|y|<0.5 的地面挖掉 1.5 m 深
      step = 前方 1.3 m 处 0.25 m 高台阶（竖直面 + 顶面平台）
      wall = 前方 0.40 m 一堵墙
      empty= 全无回波
    """
    c = dict(DEFAULTS)
    if cfg:
        c.update(cfg)
    fx = w / (2.0 * math.tan(math.radians(c["fov_h_deg"]) / 2.0))
    fy = h / (2.0 * math.tan(math.radians(c["fov_v_deg"]) / 2.0))
    cx, cy = w / 2.0, h / 2.0
    cam_h = float(c["cam_h"])
    p = math.radians(float(c["cam_pitch_deg"]))
    cp, sp = math.cos(p), math.sin(p)
    yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
    dx = (xx - cx) / fx
    dy = (yy - cy) / fy
    az = np.ones_like(dx)
    xf, yl, zu = az, -dx, -dy           # 相机系(x右 y下 z前) → 前-左-上
    xr = xf * cp + zu * sp
    zr = -xf * sp + zu * cp
    n = np.sqrt(xr * xr + yl * yl + zr * zr)
    xr, yl, zr = xr / n, yl / n, zr / n
    fwd = np.stack([np.full_like(xr, cp), np.zeros_like(xr), np.full_like(xr, -sp)], -1)
    zfr = xr * fwd[..., 0] + yl * fwd[..., 1] + zr * fwd[..., 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        tg = np.where(zr < -1e-3, (-cam_h) / zr, np.inf)
    depth = np.where(np.isfinite(tg) & (tg > 0), tg * zfr, np.inf)
    if kind == "pit":
        with np.errstate(divide="ignore", invalid="ignore"):
            gx = xr * tg
            gy = yl * tg
            hole = np.isfinite(tg) & (gx > 1.0) & (gx < 2.2) & (np.abs(gy) < 0.5)
            tb = np.where(zr < -1e-3, (-cam_h - 1.5) / zr, np.inf)
        depth = np.where(hole, tb * zfr, depth)
    elif kind == "step":
        with np.errstate(divide="ignore", invalid="ignore"):
            tw = np.where(xr > 1e-3, 1.3 / xr, np.inf)
            zw = tw * zr
            hit_w = (np.isfinite(tw) & (tw > 0) & (zw > -cam_h)
                     & (zw < -cam_h + 0.25) & (np.abs(yl * tw) < 0.6))
            depth = np.where(hit_w, tw * zfr, depth)
            tt = np.where(zr < -1e-3, (-cam_h + 0.25) / zr, np.inf)
            tx = xr * tt
            hit_t = (np.isfinite(tt) & (tt > 0) & (tx > 1.3) & (tx < 2.2)
                     & (np.abs(yl * tt) < 0.6))
            depth = np.where(hit_t, tt * zfr, depth)
    elif kind == "wall":
        with np.errstate(divide="ignore", invalid="ignore"):
            tw = np.where(xr > 1e-3, 0.40 / xr, np.inf)
            zw = tw * zr
            hit = np.isfinite(tw) & (tw > 0) & (zw > -cam_h) & (zw < 0.8)
            depth = np.where(hit, tw * zfr, depth)
    elif kind == "empty":
        return np.zeros((h, w), np.uint16)
    out = np.where(np.isfinite(depth) & (depth > 0.05) & (depth < 6.0), depth, 0.0)
    return (out * 1000).astype(np.uint16)


class SynthDepthCam(threading.Thread):
    """模拟深度源（测试/演示）：按 hz 周期把 synth_depth(kind) 喂给 guard。"""

    def __init__(self, guard: DepthGuard, kind="flat", hz=5.0):
        super().__init__(daemon=True, name="depth-synth")
        self.guard = guard
        self.kind = kind
        self.hz = float(hz)
        self.running = True
        self.error = ""
        self.frames = 0
        self.fps = self.hz
        self.fps_now = 0.0
        self._t_last = 0.0

    def run(self):
        try:
            self._frame = synth_depth(self.kind, self.guard.w, self.guard.h, self.guard.cfg)
        except Exception as e:  # noqa: BLE001
            self.error = f"合成深度失败: {e}"
            return
        while self.running:
            if self._frame is not None:
                self.guard.set_frame(self._frame, time.time())
                self.frames += 1
                self.fps_now = self.hz
                self._t_last = time.time()
            time.sleep(1.0 / max(0.5, self.hz))

    def stop(self):
        self.running = False

    def status(self):
        return dict(error=self.error, frames=self.frames, fps=round(self.fps_now, 1),
                    age_ms=(None if not self._t_last else round((time.time() - self._t_last) * 1000, 0)))


# ---------------- 独立小工具：把深度图转伪彩（调试/显示用） ----------------
def colorize(depth_mm, near_m=0.3, far_m=3.0):
    try:
        import cv2
    except Exception:
        return None
    if depth_mm is None:
        return None
    z = depth_mm.astype(np.float32) * 0.001
    n = np.clip((z - near_m) / max(1e-3, far_m - near_m), 0, 1)
    col = cv2.applyColorMap((n * 255).astype(np.uint8), cv2.COLORMAP_JET)
    col[z <= 0] = 0
    return col
