#!/usr/bin/env python3
"""快速测试：绕过 GUI，直接用 SDK 控制 GHand5 灵巧手。
对比原版 GUI 的 _send_to_hand 逻辑，排查问题到底在 SDK 还是 GUI。
"""
import math
import time
from ghand import JointCommand, JointId, ProductType
from ghand.ghand import CommType, GHand

# 关节映射（同 GUI 里 SIM_TO_HAND + HAND_JOINT_MAP）
JOINTS: list[tuple[str, JointId]] = [
    ("thumb_mcp",    JointId.THUMB_MCP),
    ("thumb_tmc_fe", JointId.THUMB_TMC_FE),
    ("thumb_tmc_aa", JointId.THUMB_TMC_AA),
    ("thumb_tmc_ps", JointId.THUMB_TMC_PS),
    ("index_pip",    JointId.FF_PIP),
    ("index_mcp",    JointId.FF_MCP),
    ("ff_mcp_aa",    JointId.FF_MCP_AA),
    ("middle_pip",   JointId.MF_PIP),
    ("middle_mcp",   JointId.MF_MCP),
    ("ring_pip",     JointId.RF_PIP),
    ("ring_mcp",     JointId.RF_MCP),
    ("little_pip",   JointId.LF_PIP),
    ("little_mcp",   JointId.LF_MCP),
]

# 硬件限位（度）
HW_LIMITS_DEG = {
    "thumb_mcp": (0, 66), "thumb_tmc_fe": (0, 50),
    "thumb_tmc_aa": (20, 90), "thumb_tmc_ps": (-10, 60),
    "index_pip": (0, 80), "index_mcp": (0, 90),
    "ff_mcp_aa": (-10, 10), "middle_pip": (0, 90),
    "middle_mcp": (0, 90), "ring_pip": (0, 90),
    "ring_mcp": (0, 90), "little_pip": (0, 74),
    "little_mcp": (0, 90),
}

def clamp(name: str, deg: float) -> float:
    lo, hi = HW_LIMITS_DEG.get(name, (-180, 180))
    return max(lo, min(hi, deg))

def send_angles(hand: GHand, angles: dict[str, float], speed=100, torque=100):
    cmds = []
    for name, jid in JOINTS:
        deg = clamp(name, angles.get(name, 0.0))
        cmds.append(JointCommand(id=jid, angle=round(deg, 2), speed=speed, torque=torque))
    try:
        hand.move_joints(cmds)
        print(f"  ✅ 已发送: {', '.join(f'{n}={angles.get(n,0):.1f}°' for n,_ in JOINTS[:3])}...")
    except Exception as e:
        print(f"  ❌ 发送失败: {e}")

def main():
    print("=" * 60)
    print("GHand5 SDK 直连测试")
    print("=" * 60)

    # 连接
    print("\n[1] 连接手...")
    hand = GHand(ProductType.G5, CommType.RS485)
    for port in ["auto", "/dev/ttyUSB0", "/dev/ttyUSB1"]:
        try:
            if hand.open(port):
                print(f"  ✅ 已连接 ({port})")
                break
        except Exception as e:
            print(f"  {port}: {e}")
    else:
        print("  ❌ 所有端口连接失败")
        return

    # 检查状态
    info = hand.get_hand_info()
    print(f"  状态: {info.state.name}, 错误: {info.error.name}")

    # 唤醒
    if info.state.name == "STOPPED":
        print("\n[2] 唤醒手 (30°)...")
        wake_angles = {name: 30.0 for name, _ in JOINTS}
        send_angles(hand, wake_angles)
        time.sleep(0.2)
        info = hand.get_hand_info()
        print(f"  状态: {info.state.name}")
        if info.state.name != "RUNNING":
            hand.stop()
            time.sleep(0.1)
            send_angles(hand, wake_angles)
            time.sleep(0.2)
            info = hand.get_hand_info()
            print(f"  状态: {info.state.name}")

    # 测试单关节控制
    print("\n[3] 测试: 发送所有关节到指定角度，然后逐个变化...")

    # 先发一次当前姿态（所有关节 30°）
    current = {name: 30.0 for name, _ in JOINTS}
    send_angles(hand, current)
    time.sleep(0.5)

    # 逐个改变关节，观察是否真的动了
    test_joints = ["thumb_mcp", "index_pip", "middle_pip", "ring_pip", "little_pip"]
    for name in test_joints:
        for target in [10.0, 50.0, 10.0]:
            current[name] = target
            print(f"\n  发送: {name} → {target:.0f}°")
            send_angles(hand, current)
            time.sleep(1.0)

    # 测完
    print("\n[4] 关闭...")
    hand.close()
    print("完成。检查手是否真的动了。")

if __name__ == "__main__":
    main()
