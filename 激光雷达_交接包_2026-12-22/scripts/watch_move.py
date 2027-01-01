"""只读采样：盯 /api/state，把 v/w/pose/斜角 记成时序，用来还原"跺脚"。

★ 为什么需要它
------------
用户反馈「跺脚」，但 /api/state 只给**当前瞬间**的 v/w。
跺脚是**时序现象**：真正要看的是 v 从 0 爬到峰值、再掉回 0 的
整个包络有没有陡坡。只看某一帧 v=0.13 完全看不出问题。

所以这个脚本做的事只有一件：**每 0.12 s 采一帧，存成 csv**，
事后画 v-t 曲线 / 看 dv/dt 有没有跳变。

★ 安全：本脚本**只 GET，不 POST**，不发任何速度指令。
"""
import json
import sys
import time
import urllib.request

URL = "http://127.0.0.1:5020/api/state"
DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 40.0
OUT = sys.argv[2] if len(sys.argv) > 2 else "scripts/_move_trace.csv"
DT = 0.12

rows = []
t0 = time.time()
prev_v = 0.0
prev_t = t0
max_jerk = 0.0
peak_v = 0.0

print(f"采样开始 {DUR:.0f}s → {OUT}")
print(f"{'t':>5} {'x':>7} {'y':>7} {'yaw':>7} {'v':>6} {'w':>7} "
      f"{'dv/dt':>7} {'tilt':>6} {'knee':>6} {' блок':>5} st")
sys.stdout.flush()

while time.time() - t0 < DUR:
    try:
        with urllib.request.urlopen(URL, timeout=2.0) as r:
            d = json.loads(r.read().decode("utf-8"))
    except Exception as e:  # noqa: BLE001
        print(f"  读失败 {e}")
        time.sleep(DT)
        continue

    n = d.get("nav") or {}
    pose = n.get("pose") or [0, 0, 0]
    v = float(n.get("v") or 0.0)
    w = float(n.get("w") or 0.0)
    now = time.time()
    dv = (v - prev_v) / max(1e-3, now - prev_t)
    if abs(dv) > max_jerk and (now - prev_t) < 0.5:
        max_jerk = abs(dv)
    prev_v, prev_t = v, now
    if abs(v) > peak_v:
        peak_v = abs(v)

    rows.append((round(now - t0, 2), pose[0], pose[1], pose[2], v, w,
                 round(dv, 2), n.get("tilt"), n.get("knee"),
                 n.get("blocked"), n.get("state")))

    print(f"{now - t0:5.1f} {pose[0]:7.3f} {pose[1]:7.3f} "
          f"{pose[2]:7.1f} {v:6.3f} {w:7.3f} {dv:7.2f} "
          f"{(n.get('tilt') or 0):6.2f} {(n.get('knee') or 0):6.1f} "
          f"{n.get('blocked'):5} {n.get('state')}")
    sys.stdout.flush()
    time.sleep(DT)

with open(OUT, "w", encoding="utf-8") as f:
    f.write("t,x,y,yaw,v,w,dvdt,tilt,knee,blocked,state\n")
    for r in rows:
        f.write(",".join(str(x) for x in r) + "\n")

print(f"\n=== 汇总 ===")
print(f"峰值速度 |v|max = {peak_v:.3f} m/s")
print(f"最大加速度跳变 |dv/dt|max = {max_jerk:.2f} m/s²")
if rows:
    print(f"终点 pose = ({rows[-1][1]:.3f}, {rows[-1][2]:.3f}) "
          f"yaw={rows[-1][3]:.1f}°")
    print(f"位移 = {((rows[-1][1]**2 + rows[-1][2]**2) ** 0.5):.3f} m")
