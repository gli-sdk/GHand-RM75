#!/usr/bin/env python3
"""Convert the RIGHT GHand5 URDF into Isaac Lab USD.

Run from the Isaac Lab environment, e.g.:
    cd /home/gl/IsaacLab-3.0.0-beta2
    ./isaaclab.sh -p /home/gl/RMGhand/scripts/convert_urdf_to_usd_right.py --headless
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description="Convert RMGhand RIGHT URDF to USD")
parser.add_argument("--urdf", type=str, default="/home/gl/RMGhand/urdf/ghand5_right_fixed.urdf")
parser.add_argument("--usd-dir", type=str, default="/home/gl/RMGhand/usd/RMGhand_right")
parser.add_argument("--collision", type=str, default="ConvexDecomposition",
                    choices=["ConvexDecomposition", "ConvexHull", "BoundingSphere", "BoundingCube"])
parser.add_argument("--self-collision", action="store_true", default=True)
parser.add_argument("--merge-fixed", action="store_true", default=False)
parser.add_argument("--fix-base", action="store_true", default=True)
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()
app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

import carb
from isaaclab.sim.converters import UrdfConverter, UrdfConverterCfg
from isaaclab.utils.assets import check_file_path
from isaaclab.utils.dict import print_dict


def main() -> None:
    urdf_path = os.path.abspath(args_cli.urdf)
    if not check_file_path(urdf_path):
        raise ValueError(f"URDF not found: {urdf_path}")

    usd_dir = os.path.abspath(args_cli.usd_dir)
    os.makedirs(usd_dir, exist_ok=True)

    cfg = UrdfConverterCfg(
        asset_path=urdf_path,
        usd_dir=usd_dir,
        fix_base=args_cli.fix_base,
        merge_fixed_joints=True,
        force_usd_conversion=True,
        self_collision=args_cli.self_collision,
        collision_type=args_cli.collision.replace("ConvexDecomposition", "Convex Decomposition"),
        ros_package_paths=[{"name": "RMGhand", "path": "/home/gl/RMGhand"}],
        joint_drive=None,
    )

    print("-" * 80)
    print(f"Input URDF (RIGHT): {urdf_path}")
    print_dict(cfg.to_dict(), nesting=0)
    print("-" * 80)

    converter = UrdfConverter(cfg)
    print(f"Generated USD: {converter.usd_path}")
    print("-" * 80)

    # If not headless, keep the window open briefly so the user can inspect.
    carb_settings_iface = carb.settings.get_settings()
    local_gui = carb_settings_iface.get("/app/window/enabled")
    livestream_gui = carb_settings_iface.get("/app/livestream/enabled")
    if local_gui or livestream_gui:
        import omni.usd
        import omni.kit.app

        omni.usd.get_context().open_stage(converter.usd_path)
        app = omni.kit.app.get_app_interface()
        import contextlib
        with contextlib.suppress(KeyboardInterrupt):
            for _ in range(300):
                app.update()

    simulation_app.close()


if __name__ == "__main__":
    main()
