#!/usr/bin/env python3
"""Convert RealMan teach pendant trajectory to RMGhand recording format.

The teach file contains lines like:
    {"point":[101796,34948,372,-93669,416,346,315]}
where each value is joint angle in 0.001 degrees.

This script converts to radians and replaces the first 7 joints (arm) in a
25-DOF recording template, keeping the hand joints unchanged.

Usage:
    # Use all frames (8313 frames -> ~138 s playback at 60 Hz)
    python3 /home/gl/RMGhand/config/convert_teach_to_recording.py \
        /home/gl/下载/7_14_1.txt

    # Downsample every 5th frame to shorten playback
    python3 /home/gl/RMGhand/config/convert_teach_to_recording.py \
        /home/gl/下载/7_14_1.txt --downsample 5

    # Also remove near-duplicate frames
    python3 /home/gl/RMGhand/config/convert_teach_to_recording.py \
        /home/gl/下载/7_14_1.txt --downsample 5 --compress
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path


ARM_DOF = 7
TOTAL_DOF = 25


def parse_teach_file(path: Path) -> list[list[float]]:
    """Parse RealMan teach file, return list of 7-DOF joint positions in radians."""
    frames: list[list[float]] = []
    with path.open("r", encoding="utf-8") as f:
        for lineno, line in enumerate(f, start=1):
            line = line.strip()
            if not line:
                continue
            try:
                data = json.loads(line)
            except json.JSONDecodeError as e:
                raise ValueError(f"Invalid JSON on line {lineno}: {e}") from e
            point = data.get("point")
            if not isinstance(point, list) or len(point) != ARM_DOF:
                raise ValueError(
                    f"Line {lineno}: expected {ARM_DOF} joints, got {point!r}"
                )
            # RealMan teach file uses 0.001 degree units.
            rads = [v / 1000.0 * math.pi / 180.0 for v in point]
            frames.append(rads)
    return frames


def load_template(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as f:
        return json.load(f)


def compress_frames(frames: list[dict], threshold: float = 0.0015) -> list[dict]:
    """Drop near-duplicate frames while keeping first and last."""
    if len(frames) < 3:
        return frames
    compressed = [frames[0]]
    last = frames[0]["joints"]
    for frame in frames[1:-1]:
        cur = frame["joints"]
        max_delta = max(abs(a - b) for a, b in zip(cur, last))
        if max_delta > threshold:
            compressed.append(frame)
            last = cur
    compressed.append(frames[-1])
    return compressed


def upsample_frames(frames: list[dict], factor: int) -> list[dict]:
    """Linearly interpolate frames to slow down playback.

    factor=2 inserts 1 frame between each pair -> playback 2x slower.
    factor=3 inserts 2 frames -> playback 3x slower.
    """
    if factor <= 1 or len(frames) < 2:
        return frames
    out: list[dict] = []
    for i in range(len(frames) - 1):
        a = frames[i]
        b = frames[i + 1]
        out.append(a)
        for k in range(1, factor):
            alpha = k / factor
            interp_joints = [
                x + alpha * (y - x)
                for x, y in zip(a["joints"], b["joints"])
            ]
            out.append(
                {
                    "joints": interp_joints,
                    "grasp_force": a["grasp_force"],
                    "bottle_frozen": a["bottle_frozen"],
                }
            )
    out.append(frames[-1])
    return out


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Convert RealMan teach trajectory to RMGhand recording JSON."
    )
    parser.add_argument("teach_file", type=Path, help="Path to RealMan teach .txt file")
    parser.add_argument(
        "--template",
        type=Path,
        default=Path("/home/gl/RMGhand/config/rmg_recording.json"),
        help="Recording template for metadata and hand joints",
    )
    parser.add_argument(
        "-o",
        "--output",
        type=Path,
        default=Path("/home/gl/RMGhand/config/rmg_recording.json"),
        help="Output recording JSON path",
    )
    parser.add_argument(
        "--downsample",
        type=int,
        default=1,
        help="Use every Nth frame (default: 1 = keep all frames)",
    )
    parser.add_argument(
        "--compress",
        action="store_true",
        help="Remove near-duplicate frames after downsampling",
    )
    parser.add_argument(
        "--upsample",
        type=int,
        default=1,
        help="Insert N-1 interpolated frames between each pair to slow playback "
             "(default: 1 = no upsampling, 2 = 2x slower, 3 = 3x slower)",
    )
    parser.add_argument(
        "--grasp-force",
        action="store_true",
        help="Set grasp_force=true for all frames (default: false)",
    )
    parser.add_argument(
        "--no-bottle-frozen",
        action="store_true",
        help="Set bottle_frozen=false for all frames (default: true)",
    )
    parser.add_argument(
        "--record-hz",
        type=int,
        default=None,
        help="Playback frame rate in Hz (default: from template, usually 60). "
             "Higher = faster playback. 120 = 2x, 180 = 3x, 240 = 4x.",
    )
    args = parser.parse_args()

    if args.downsample < 1:
        parser.error("--downsample must be >= 1")
    if args.upsample < 1:
        parser.error("--upsample must be >= 1")

    print(f"[INFO] Reading teach file: {args.teach_file}")
    teach_frames = parse_teach_file(args.teach_file)
    print(f"[INFO] Loaded {len(teach_frames)} teach frames")

    print(f"[INFO] Reading template: {args.template}")
    template = load_template(args.template)
    if not template.get("trajectory"):
        raise ValueError("Template recording has no trajectory")
    template_joints = template["trajectory"][0]["joints"]
    if len(template_joints) != TOTAL_DOF:
        raise ValueError(
            f"Template expected {TOTAL_DOF} joints, got {len(template_joints)}"
        )

    # Downsample
    if args.downsample > 1:
        teach_frames = teach_frames[:: args.downsample]
        print(f"[INFO] Downsampled to {len(teach_frames)} frames")

    grasp_force = args.grasp_force
    bottle_frozen = not args.no_bottle_frozen

    out_frames: list[dict] = []
    for arm in teach_frames:
        joints = list(template_joints)  # copy hand + passive joints from template
        joints[:ARM_DOF] = arm          # replace arm joints
        out_frames.append(
            {
                "joints": joints,
                "grasp_force": grasp_force,
                "bottle_frozen": bottle_frozen,
            }
        )

    if args.compress:
        before = len(out_frames)
        out_frames = compress_frames(out_frames)
        print(f"[INFO] Compressed: {before} -> {len(out_frames)} frames")

    if args.upsample > 1:
        before = len(out_frames)
        out_frames = upsample_frames(out_frames, args.upsample)
        print(f"[INFO] Upsampled: {before} -> {len(out_frames)} frames "
              f"(playback {args.upsample}x slower)")

    record_hz = args.record_hz if args.record_hz else template.get("record_hz", 60)

    output = {
        "format_version": 2,
        "sim_dt": template.get("sim_dt", 1.0 / 240.0),
        "record_hz": record_hz,
        "joint_count": TOTAL_DOF,
        "frame_count": len(out_frames),
        "trajectory": out_frames,
    }

    # Make output directory if user specified a different path.
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", encoding="utf-8") as f:
        json.dump(output, f, indent=2)

    print(f"[INFO] Wrote {len(out_frames)} frames to {args.output}")
    duration = len(out_frames) / record_hz
    suffix = f" ({args.upsample}x slow motion)" if args.upsample > 1 else ""
    print(f"[INFO] Expected playback duration: {duration:.1f} s @ {record_hz} Hz{suffix}")


if __name__ == "__main__":
    main()
