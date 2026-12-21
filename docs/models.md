# Models and trajectories

[Home](../README.md) · [简体中文](models.zh.md)

## Joint names

A recording contains seven arm joints (`joint_1` through `joint_7`), 13 active hand joints and five coupled joints (thumb IP and four finger DIPs).

| Finger | Active joints |
| --- | --- |
| Thumb | `thumb_mcp`, `thumb_tmc_fe`, `thumb_tmc_aa`, `thumb_tmc_ps` |
| Index | `index_pip`, `index_mcp`, `ff_mcp_aa` (abduction) |
| Middle | `middle_pip`, `middle_mcp` |
| Ring | `ring_pip`, `ring_mcp` |
| Little | `little_pip`, `little_mcp` |

Both quick-start URDFs use `ff_mcp_aa`. The alternative [right-hand model](../urdf/RMGhand_right.urdf) uses `index_mcp_aa`.

## Recordings

Taught text poses use degrees. Recordings use radians. Back up the [right](../config/rmg_recording.json) and [left](../config/rmg_left_recording.json) recordings before saving new motions.

- [Scene configuration](../config/pick_place_poses.yaml) sets arm poses, hand shapes and timing.
- [Convert taught trajectories](../config/convert_teach_to_recording.py) from RealMan to the recording format.
- [Merge recordings](../config/merge_arm_hand_recording.py) to combine arm trajectories and finger movements.

## Rebuild models

| Model | Build assembly URDF | Convert to USD |
| --- | --- | --- |
| Arm and right hand | [build_rmg_urdf.py](../scripts/build_rmg_urdf.py) | [convert_urdf_to_usd.py](../scripts/convert_urdf_to_usd.py) |
| Arm and left hand | [build_rmg_left_urdf.py](../scripts/build_rmg_left_urdf.py) | [convert_urdf_to_usd_left.py](../scripts/convert_urdf_to_usd_left.py) |

The right-hand builder reads `~/RM75-B/urdf/RM75-B.urdf` and `~/GHand/ghand-assets/ghand5_system/urdf/ghand5_right.urdf`. Override these paths with `--arm` and `--hand`. Skip the build step if you edited the combined URDF directly.

```bash
cd "$HOME/RMGhand"
conda activate isaaclab_stable
python scripts/build_rmg_urdf.py
python scripts/convert_urdf_to_usd.py --headless
```

Check the output location. The right-hand simulator defaults to `usd/v2/RMGhand.usda`. Pass `--usd` to load a different file.
