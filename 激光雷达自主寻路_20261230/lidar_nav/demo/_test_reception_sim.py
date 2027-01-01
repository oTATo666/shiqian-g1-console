# -*- coding: utf-8 -*-
"""全栈联调（离线）：仿真房间 + 导演剧本 + 寻人器（不连真机）。

验证：lIDAR_NAV 的 NavRunner 能直接被旧 reception 导演驱动，
      并且 RecepcionSession 的找人看守线程能工作。
"""
import os
import sys
import time

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))

from core.runner import NavRunner  # noqa: E402
from core.sim import SimBackend  # noqa: E402
from core.reception import (PersonFinder, ReceptionIo,  # noqa: E402
                            ReceptionSession)

CLOUD = os.path.join(HERE, "demo", "scene_lab.json")


def main():
    b = SimBackend(CLOUD)
    r = NavRunner(b, sim=True)
    r.set_vmax(0.15)
    r.set_wmax(0.30)
    r.start()
    io = ReceptionIo(cloud_provider=lambda: r.backend.cloud_body())
    f = PersonFinder(lambda: r.backend.cloud_body())
    io.finder = f
    s = ReceptionSession(nav=r, io=io, log=lambda m: None, dry=True)
    ok, m = s.load_script({
        "name": "t",
        "stations": {"展台A": [2.0, 0.8]},
        "script": [{"do": "goto", "station": "展台A", "timeout": 30},
                   {"do": "stop"}],
    })
    print("load", ok, m)
    d = s.make_director()
    print("director", d is not None)
    r.waypoints.update({"展台A": [2.0, 0.8]})
    ok, m = d.start()
    print("start", ok, m)
    t0 = time.time()
    while time.time() - t0 < 30:
        st = d.status()
        if st["state"] in ("done", "idle", "error"):
            break
        time.sleep(0.3)
    sn = r.snapshot()
    print("director state", d.status()["state"],
          "pos=%.2f,%.2f" % (sn["x"], sn["y"]))
    lp = f.snapshot()
    print("person", lp.get("person"), "vote", lp.get("vote"))
    s.close()
    r.shutdown()
    print("DONE")


if __name__ == "__main__":
    main()
