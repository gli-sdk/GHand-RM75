#!/usr/bin/env python3
"""测试使能 GHand —— 尝试不同 mode register 值让手从 STOPPED → RUNNING."""
import time, logging
from ghand import ProductType, configure_logging
from ghand.ghand import CommType, GHand, JointCommand, JointId, CtrlMode

configure_logging(level=logging.INFO)

def test():
    hand = GHand(ProductType.G5, CommType.RS485)
    if not hand.open("auto"):
        print("连接失败")
        return

    # 初始状态
    info = hand.get_hand_info()
    print(f"\n初始状态: state={info.state.name}, error={info.error.name}, temp={info.temperature}°C")
    htype = hand.get_hand_type()
    print(f"手类型: {htype}")

    # 尝试不同的启用方式
    tests = [
        # (描述, register, value)
        ("CtrlMode.POSITION (SDK默认)", None, None),  # 直接用 SDK move_joints
    ]

    # 先用 SDK 默认方式
    print("\n--- 测试 1: SDK move_joints (CtrlMode.POSITION) ---")
    joints = [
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
    result = hand.move_joints(joints, mode=CtrlMode.POSITION)
    print(f"move_joints 返回: {result}")
    time.sleep(0.3)
    info = hand.get_hand_info()
    print(f"发送后状态: state={info.state.name}, error={info.error.name}")

    if info.state.name == "STOPPED":
        # 方式2: 直接写 mode register 0x0010
        print("\n--- 测试 2: 直接写 register 0x0010 ---")
        test_values = [
            (0x0000, "0x0000 (POSITION)"),
            (0x0100, "0x0100 (enable+POSITION?)"),
            (0x0002, "0x0002"),
            (0x0008, "0x0008"),
            (0x0101, "0x0101 (enable+TORQUE?)"),
            (0x00FF, "0x00FF"),
        ]
        client = hand._comm._client
        slave_id = hand._comm._slave_id
        for val, desc in test_values:
            try:
                result = client.write_register(0x0010, val, device_id=slave_id)
                print(f"  写 {desc} → {'OK' if not result.isError() else 'ERR'}")
                time.sleep(0.2)
                info = hand.get_hand_info()
                print(f"    状态: {info.state.name}")
                if info.state.name == "RUNNING":
                    print(f"  ★ {desc} 成功使能!")
                    # 尝试发送关节角度
                    hand.move_joints(joints, mode=CtrlMode.POSITION)
                    time.sleep(0.3)
                    info = hand.get_hand_info()
                    print(f"    move_joints 后: {info.state.name}")
                    break
            except Exception as e:
                print(f"  写 {desc} 失败: {e}")

        # 方式3: 尝试先 stop 再 move
        print("\n--- 测试 3: stop → move_joints ---")
        hand.stop()
        time.sleep(0.2)
        info = hand.get_hand_info()
        print(f"stop 后: {info.state.name}")
        hand.move_joints(joints, mode=CtrlMode.POSITION)
        time.sleep(0.3)
        info = hand.get_hand_info()
        print(f"move_joints 后: {info.state.name}")

        # 方式4: 读取关节看看手是否响应
        print("\n--- 测试 4: 读取当前关节角度 ---")
        current = hand.get_joints()
        for j in current:
            if j.id in [1, 7, 11, 14, 17]:  # THUMB_MCP, FF_MCP, MF_MCP, RF_MCP, LF_MCP
                print(f"  {JointId(j.id).name}: angle={j.angle:.1f}°, state={j.state.name}")

    hand.close()

if __name__ == "__main__":
    test()
