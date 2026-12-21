# 模型与轨迹

[项目首页](../README.zh.md) · [English](models.md)

RM75-B 的关节为 `joint_1` 至 `joint_7`。GHand 5 模型包含 13 个主动关节和 5 个被动关节，组合轨迹共记录 25 个关节。

| 部位 | 主动关节 |
| --- | --- |
| 拇指 | `thumb_mcp`、`thumb_tmc_fe`、`thumb_tmc_aa`、`thumb_tmc_ps` |
| 食指 | `index_pip`、`index_mcp`、`ff_mcp_aa`（外展） |
| 中指 | `middle_pip`、`middle_mcp` |
| 无名指 | `ring_pip`、`ring_mcp` |
| 小指 | `little_pip`、`little_mcp` |

上表对应快速开始使用的左右手组合 URDF。另一个右手模型 [RMGhand_right.urdf](../urdf/RMGhand_right.urdf) 将食指外展关节命名为 `index_mcp_aa`。

拇指 IP 和其余四指的 DIP 为联动关节，无需单独下发目标。示教文本中的关节角使用度，录制轨迹中的关节角使用弧度。

| 文件 | 用途 |
| --- | --- |
| [pick_place_poses.yaml](../config/pick_place_poses.yaml) | 设置场景、机械臂姿态、手型和动作时序 |
| [右手轨迹](../config/rmg_recording.json) · [左手轨迹](../config/rmg_left_recording.json) | 保存和回放关节运动，重新录制前建议备份 |
| [convert_teach_to_recording.py](../config/convert_teach_to_recording.py) | 将 RealMan 示教轨迹转换为录制格式 |
| [merge_arm_hand_recording.py](../config/merge_arm_hand_recording.py) | 合并机械臂轨迹和手指动作 |

## 重新生成模型

仅在修改模型后执行。若已修改仓库中的组合 URDF，可直接运行转换脚本，跳过构建步骤。

| 模型 | 构建组合 URDF | 转换 USD |
| --- | --- | --- |
| 机械臂与右手 | [build_rmg_urdf.py](../scripts/build_rmg_urdf.py) | [convert_urdf_to_usd.py](../scripts/convert_urdf_to_usd.py) |
| 机械臂与左手 | [build_rmg_left_urdf.py](../scripts/build_rmg_left_urdf.py) | [convert_urdf_to_usd_left.py](../scripts/convert_urdf_to_usd_left.py) |

右手构建脚本默认读取外部文件 `~/RM75-B/urdf/RM75-B.urdf` 和 `~/GHand/ghand-assets/ghand5_system/urdf/ghand5_right.urdf`。可通过 `--arm` 和 `--hand` 指定其他源文件。

```bash
cd "$HOME/RMGhand"
conda activate isaaclab_stable
python scripts/build_rmg_urdf.py
python scripts/convert_urdf_to_usd.py --headless
```

转换完成后，核对输出路径。右手仿真默认读取 `usd/v2/RMGhand.usda`，可用 `--usd` 指定新生成的文件。
