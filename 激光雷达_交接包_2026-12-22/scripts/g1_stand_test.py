# -*- coding: utf-8 -*-
"""起立验证：FSM 0（零力矩）→ 站立。

为什么先做这一步
----------------
无论走"固件上半身表演"还是"我们自己的 L3 整身舞"，
**腿必须先有支撑**。现在 FSM=0、力矩 0.09 N·m，腿是软的。
不解决这个，后面所有讨论（跳舞/走路/接待）都是空的。

安全前提（已确认）
------------------
· 机器人挂在吊架上（用户确认）
· 周围 1.5 m 无人
· 遥控器在手，随时可急停

用法:
    python scripts/g1_stand_test.py            # 真机执行
    python scripts/g1_stand_test.py --dry      # 只打印流程
    python scripts/g1_stand_test.py --kind lie # 躺姿起身
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from pipeline.reception.robot import G1Link, STANDING_FSM  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry", action="store_true", help="演练，不发指令")
    ap.add_argument("--kind", default="squat", choices=["squat", "lie"])
    ap.add_argument("--timeout", type=float, default=15.0)
    ap.add_argument("--iface", default="auto")
    args = ap.parse_args()

    link = G1Link(iface=args.iface, dry_run=args.dry)

    print("=" * 64)
    print("【1】连接与体检")
    link.connect()
    st = link._refresh()
    name, fsm = link.mode()
    print(f"    运控模式 = {name!r}   FSM = {fsm}")
    print(f"    倾角 {st.tilt_deg:.1f}°   使能电机 {st.enabled}/29")
    print(f"    电池 {st.battery:.1f} V")

    if name != "ai":
        print(f"\n✗ 当前不是 ai 模式（{name!r}），腿没有固件平衡，起立无意义。")
        print("  请用遥控器 L2+B 进阻尼、再 L2+A 回主运控。")
        sys.exit(2)

    # 已经站着就不折腾
    if fsm in STANDING_FSM and st.tilt_deg < 12:
        print(f"\n✓ 已经处于站立状态（FSM={fsm}, 倾角 {st.tilt_deg:.1f}°），无需动作。")
        sys.exit(0)

    print("\n【2】请求起身")
    print("    ⚠ 请确认：吊架已挂好 / 周围无人 / 遥控器在手")
    if not args.dry:
        for i in (3, 2, 1):
            print(f"    {i} …")
            time.sleep(1.0)

    ok = link.stand(kind=args.kind, timeout=args.timeout)

    print("\n【3】结果")
    st = link._refresh()
    name, fsm = link.mode()
    print(f"    FSM = {fsm}   倾角 {st.tilt_deg:.1f}°   使能 {st.enabled}/29")
    if ok:
        print("    ✓ 起立成功，腿已有固件平衡 → 后续表演/走路的前提具备了")
    else:
        print("    ✗ 起立未成功。排查顺序：")
        print("      1. 地面是否太软/太滑（吊架下尤其容易误判）")
        print("      2. 是否此机型该用 --kind lie")
        print("      3. 遥控器能否手动起身（手动行=软件问题，手动不行=硬件/姿态问题）")


if __name__ == "__main__":
    main()