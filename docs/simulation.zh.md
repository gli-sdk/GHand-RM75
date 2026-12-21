# 仿真指南

[项目首页](../README.zh.md) · [English](simulation.md)

以下示例在 Ubuntu 22.04 的 Bash 终端中运行。右手仿真直接使用仓库中的 [USD 模型](../usd/v2/RMGhand.usda)，无需连接硬件、安装 ROS 2 或重新转换模型。

> **运行纯仿真前，请先退出实机控制面板和机械臂转发进程 `arm_direct_publisher.py`。** 仿真与实机共用 `/tmp/rmg_control.json`（右手）和 `/tmp/rmg_left_control.json`（左手）。请勿同时运行多个写入同一控制文件的面板。

## 1. 获取项目

```bash
git clone https://gitee.com/glitech/ghand_rm75.git "$HOME/RMGhand"
cd "$HOME/RMGhand"
```

脚本会根据自身位置查找仓库内的模型和配置。可以将仓库克隆到任意目录，后续命令中的 `~/RMGhand` 请换成实际仓库目录。

## 2. 准备仿真环境

项目的参考环境为 Python 3.11、Isaac Sim 5.1.0、Isaac Lab 2.3.2 和 NVIDIA RTX 显卡。请按 [Isaac Lab 安装指南](https://isaac-sim.github.io/IsaacLab/v2.3.2/source/setup/installation/index.html) 配置仿真环境。下文假设 Conda 环境名为 `isaaclab_stable`。

```bash
conda activate isaaclab_stable
python -c "import isaacsim, isaaclab, yaml, tkinter"
```

如果导入失败，请检查当前 Python 环境。控制面板需要 Tkinter 和 PyYAML，仿真脚本还需要 Isaac Lab 的运行时依赖。

## 3. 启动右手仿真

在终端 A 中启动仿真，等待场景加载完成。

```bash
cd "$HOME/RMGhand"
conda activate isaaclab_stable
python -u scripts/run_rmg_pick_place.py --mode gui
```

在终端 B 中打开控制面板。

```bash
cd "$HOME/RMGhand"
conda activate isaaclab_stable
python scripts/control_rmg_gui.py
```

拖动一个关节滑块，确认场景中的对应关节随之运动。尝试抓瓶时，先固定水瓶，将手移到瓶身旁，启用力控模式并逐步合拢手指。点击「释放水瓶」后抬起机械臂，观察水瓶是否随手移动。点击「Open Hand」可张开手指。

**只想查看轨迹回放**时，退出上述仿真和面板，在终端 A 中运行以下命令。自动模式优先使用 [右手录制轨迹](../config/rmg_recording.json)。

```bash
python -u scripts/run_rmg_pick_place.py --mode auto
```

## 左手仿真

[左手仿真脚本](../scripts/run_rmg_left_pick_place.py) 默认加载 [左手组合模型](../usd/RMGhand_left/RMGhand_left.usda)，使用独立的控制文件和录制轨迹。在仿真环境的仓库根目录运行以下命令即可回放。

```bash
python -u scripts/run_rmg_left_pick_place.py --mode auto
```

[左手跟随面板](../scripts/control_rmg_left_gui.py) 包含通过 SDK 将仿真关节位置发送给真实灵巧手的逻辑。仅查看仿真时无需启动该面板。
