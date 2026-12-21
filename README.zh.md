# GHand-RM75

[English](README.md) | **简体中文**

使用 RealMan RM75-B 七轴机械臂和 GHand 5 左手或右手完成抓取与放置。你可以在 Isaac Lab 中调整关节、录制和回放轨迹，也可以通过桌面面板控制实机。

[仿真指南](docs/simulation.zh.md) · [实机部署](docs/real_robot.zh.md) · [模型与轨迹](docs/models.zh.md)

## 实机演示

![RM75-B 与 GHand 5 配合抓起水瓶、抬升并放回原位](demo/rm75-grasp.gif)

3.5 倍速预览 

## 选择起点

| 目标 | 所需环境 | 入口 |
|---|---|---|
| 查看组合模型 | URDF 或 USD 查看器 | [右手 URDF](urdf/RMGhand.urdf) · [左手 URDF](urdf/RMGhand_left.urdf) · [USD](usd/) |
| 模拟抓取 | NVIDIA RTX 显卡、Isaac Sim 5.1.0、Isaac Lab 2.3.2 | [启动仿真](docs/simulation.zh.md) |
| 操作实机 | RM75-B、GHand 5、ROS 2 Humble 和设备驱动 | [连接与控制](docs/real_robot.zh.md) |
| 导入示教动作 | 机械臂轨迹和手指关键帧 | [轨迹转换](docs/models.zh.md) |

## 快速开始

以下命令适用于 Ubuntu 22.04。仓库已包含仿真模型，首次运行无需转换 URDF。

```bash
git clone https://gitee.com/glitech/ghand_rm75.git "$HOME/RMGhand"
cd "$HOME/RMGhand"
```

### 预览右手仿真

先按[仿真指南](docs/simulation.zh.md)准备 Python 3.11 环境。仿真无需 ROS 2 或实机。

> **运行仿真前**，退出实机面板和 `arm_direct_publisher.py`。仿真和实机共用控制文件。

```bash
cd "$HOME/RMGhand"
conda activate isaaclab_stable
python -u scripts/run_rmg_pick_place.py --mode gui
```

场景加载后，在第二个终端打开控制面板。拖动滑块，观察对应关节是否随之运动。

```bash
cd "$HOME/RMGhand"
conda activate isaaclab_stable
python scripts/control_rmg_gui.py
```

### 连接实机

下图仅表示通信链路。使用机械臂工具端 RS485 时，灵巧手通过机械臂控制器通信。

```text
PC ── ROS 2 / rm_driver ── RM75-B ── RS485 ── GHand 5
PC ── USB / RS485 ─────────────────────────── GHand 5
PC ── EtherCAT ────────────────────────────── GHand 5
```

按[实机部署指南](docs/real_robot.zh.md)选择一种灵巧手通信方式。启动前确认急停可用并清空运动区域。直驱面板可独立控制灵巧手，关闭机械臂同步后手指仍可能运动。

## 相关项目

- [GHand Python SDK](https://github.com/gli-sdk/GHand-Python-SDK) · 灵巧手控制与反馈
- [GHand Assets](https://github.com/gli-sdk/GHand-Assets) · 灵巧手模型与网格
- [RealMan ROS 2](https://github.com/RealManRobot/ros2_rm_robot) · 机械臂驱动与消息接口

## 参与贡献

欢迎提交 Issue 和 Pull Request。请附上运行环境、左右手型号、复现步骤和日志。实机问题请注明控制器代数与通信方式。

## 联系我们

产品咨询与商务合作，请联系 [info@glitech.com](mailto:info@glitech.com)。

## 许可证

GHand-RM75 的原创代码采用 [Apache License 2.0](LICENSE)。第三方代码和模型资产的使用与分发条件请查阅各自的许可说明。
