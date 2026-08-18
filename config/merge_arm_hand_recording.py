#!/usr/bin/env python3
"""合并臂+手录制文件。

用法:
  python3 /home/gl/RMGhand/config/merge_arm_hand_recording.py \
      --arm /home/gl/RMGhand/config/rmg_left_recording_arm.json \
      --hand /home/gl/RMGhand/config/rmg_left_recording_hand.json \
      -o /home/gl/RMGhand/config/rmg_left_recording.json

说明:
  --arm  : 只有臂关节的录制文件（从示教.txt转换来的，手关节固定）
  --hand : 带手动画的录制文件（仿真录制的，臂关节不动）
  -o     : 合并输出

合并后:
  臂关节 = arm 文件的臂轨迹
  手关节 = hand 文件的手轨迹（循环/插值对齐到 arm 帧数）
"""

import argparse
import json
import math
from pathlib import Path

ARM_DOF = 7


def load_recording(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as f:
        return json.load(f)


def main():
    parser = argparse.ArgumentParser(description="Merge arm + hand recordings")
    parser.add_argument("--arm", type=Path, required=True, help="Arm recording JSON")
    parser.add_argument("--hand", type=Path, required=True, help="Hand recording JSON")
    parser.add_argument("-o", "--output", type=Path,
                        default=Path("/home/gl/RMGhand/config/rmg_left_recording.json"))
    args = parser.parse_args()

    arm_data = load_recording(args.arm)
    hand_data = load_recording(args.hand)

    arm_frames = arm_data["trajectory"]
    hand_frames = hand_data["trajectory"]
    total_dof = arm_data.get("joint_count", len(arm_frames[0]["joints"]))

    print(f"Arm 文件: {len(arm_frames)} frames")
    print(f"Hand 文件: {len(hand_frames)} frames")
    print(f"合并 DOF: {total_dof}")

    # 以 arm 帧数为基准，手轨迹循环/插值对齐
    merged = []
    for i, arm_frame in enumerate(arm_frames):
        # 手帧: 按比例映射到 hand 帧范围
        hand_idx = int(i * len(hand_frames) / len(arm_frames))
        hand_idx = min(hand_idx, len(hand_frames) - 1)
        hand_frame = hand_frames[hand_idx]

        joints = list(arm_frame["joints"])        # 臂在 0-6
        joints[ARM_DOF:] = hand_frame["joints"][ARM_DOF:]  # 手在 7+

        merged.append({
            "joints": joints,
            "grasp_force": hand_frame.get("grasp_force", True),
            "bottle_frozen": arm_frame.get("bottle_frozen", True),
        })

    output = {
        "format_version": 2,
        "sim_dt": arm_data.get("sim_dt", 1.0 / 240.0),
        "record_hz": arm_data.get("record_hz", 60),
        "joint_count": total_dof,
        "frame_count": len(merged),
        "trajectory": merged,
    }

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", encoding="utf-8") as f:
        json.dump(output, f, indent=2)

    duration = len(merged) / 60.0
    print(f"合并: {len(merged)} frames, 预计回放 {duration:.1f} 秒 → {args.output}")


if __name__ == "__main__":
    main()
