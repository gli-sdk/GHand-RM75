#!/usr/bin/env python3
"""测试 get_joints() 是否干扰 move_joints 的使能。"""
import time, logging
from ghand import ProductType, configure_logging
from ghand.ghand import CommType, GHand, JointCommand, JointId, CtrlMode

configure_logging(level=logging.INFO)

def make_joints():
    return [
        JointCommand(id=JointId.THUMB_MCP, angle=10, speed=100, torque=100),
        JointCommand(id=JointId.THUMB_TMC_FE, angle=10, speed=100, torque=100),
        JointCommand(id=JointId.THUMB_TMC_AA, angle=30, speed=100, torque=100),
        JointCommand(id=JointId.THUMB_TMC_PS, angle=0, speed=100, torque=100),
        JointCommand(id=JointId.FF_PIP, angle=10, speed=100, torque=100),
        JointCommand(id=JointId.FF_MCP, angle=10, speed=100, torque=100),
        JointCommand(id=JointId.FF_MCP_AA, angle=0, speed=100, torque=100),
        JointCommand(id=JointId.MF_PIP, angle=10, speed=100, torque=100),
        JointCommand(id=JointId.MF_MCP, angle=10, speed=100, torque=100),
        JointCommand(id=JointId.RF_PIP, angle=10, speed=100, torque=100),
        JointCommand(id=JointId.RF_MCP, angle=10, speed=100, torque=100),
        JointCommand(id=JointId.LF_PIP, angle=10, speed=100, torque=100),
        JointCommand(id=JointId.LF_MCP, angle=10, speed=100, torque=100),
    ]

# 测试 A: 不调 get_joints (baseline)
print("=" * 50)
print("测试 A: open → move_joints")
hand = GHand(ProductType.G5, CommType.RS485)
hand.open("auto")
info = hand.get_hand_info()
print(f"初始: {info.state.name}")
hand.move_joints(make_joints(), mode=CtrlMode.POSITION)
time.sleep(0.2)
info = hand.get_hand_info()
print(f"move_joints 后: {info.state.name}")
hand.close()
time.sleep(0.5)

# 测试 B: 调 get_joints 后立即 move_joints
print("\n" + "=" * 50)
print("测试 B: open → get_joints → move_joints")
hand = GHand(ProductType.G5, CommType.RS485)
hand.open("auto")
info = hand.get_hand_info()
print(f"初始: {info.state.name}")
joints = hand.get_joints()
print(f"get_joints 读到 {len(joints)} 个关节")
hand.move_joints(make_joints(), mode=CtrlMode.POSITION)
time.sleep(0.2)
info = hand.get_hand_info()
print(f"move_joints 后: {info.state.name}")
hand.close()
time.sleep(0.5)

# 测试 C: get_joints 后等几秒再 move_joints (模拟 GUI 等待仿真)
print("\n" + "=" * 50)
print("测试 C: open → get_joints → 等3秒 → move_joints")
hand = GHand(ProductType.G5, CommType.RS485)
hand.open("auto")
info = hand.get_hand_info()
print(f"初始: {info.state.name}")
joints = hand.get_joints()
print(f"get_joints 读到 {len(joints)} 个关节")
print("等待 3 秒...")
time.sleep(3)
hand.move_joints(make_joints(), mode=CtrlMode.POSITION)
time.sleep(0.2)
info = hand.get_hand_info()
print(f"move_joints 后: {info.state.name}")
hand.close()
