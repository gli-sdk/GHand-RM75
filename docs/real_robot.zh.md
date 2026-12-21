# 实机部署

[项目首页](../README.zh.md) · [English](real_robot.md)

实机直驱无需安装 Isaac Lab。

> **实机脚本可以驱动设备运动。** 连接前请核对设备型号、供电、从站地址、关节限位和急停状态，清空工作区域。仓库中的示教点和轨迹来自特定工位，请先按实际安装位置重新标定，再进行低速单步验证。机械臂同步开关只控制机械臂，直驱面板仍可向灵巧手发送指令。

## 选择通信方式

| 控制对象 | 通信链路 | 所需组件 |
| --- | --- | --- |
| RM75-B | 控制文件 → [机械臂转发程序](../hardware/arm_direct_publisher.py) → ROS 2 → `rm_driver` | ROS 2 Humble、RealMan 驱动 |
| GHand 5 工具端 RS485 | 虚拟串口 → [Modbus 转发程序](../hardware/ghand_modbus_relay.py) → ROS 2 → 机械臂工具端 | RealMan 驱动、与控制器代数匹配的转发参数 |
| GHand 5 USB 转 RS485 | 支持直连的面板 → GHand Python SDK → 串口 | SDK 和串口访问权限 |
| GHand 5 EtherCAT | 工业演示面板 → GHand Python SDK → 网卡 | SDK 和 EtherCAT 网卡配置 |

## 准备驱动和 SDK

机械臂示例使用 [RealMan ROS 2 驱动](https://github.com/RealManRobot/ros2_rm_robot) 的 `humble` 分支，项目参考版本为 1.7.0。请按上游说明安装 ROS 2 Humble、驱动库和构建依赖。以下命令假设工作空间为 `~/rmg_ws`。

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/rmg_ws/src
cd ~/rmg_ws/src
git clone -b humble https://github.com/RealManRobot/ros2_rm_robot.git
```

编译前，在 `rm_driver/config/rm_75_config.yaml` 中将 `arm_ip` 设为机械臂地址，`udp_ip` 设为接收上报数据的本机地址。使用工具端灵巧手上报时，核对 `udp_hand` 配置。

```bash
cd ~/rmg_ws
colcon build --packages-select rm_ros_interfaces
source install/setup.bash
colcon build
```

使用 SDK 的面板还需要单独安装 GHand Python SDK。在运行面板的 Python 环境中检查依赖。

```bash
python3 -c "import ghand, tkinter, yaml"
```

## 启动机械臂和灵巧手

以下以第三代控制器、工具端 RS485 为例。每个进程使用独立终端，先在每个终端加载环境并进入仓库。

```bash
source /opt/ros/humble/setup.bash
source ~/rmg_ws/install/setup.bash
cd "$HOME/RMGhand"
```

按顺序启动同一列的程序。示例中右手从站地址为 50，左手为 49。请根据实际设备调整 `--gen` 和 `--slave-id`。

| 终端 | 右手 | 左手 |
| --- | --- | --- |
| 1 · 机械臂驱动 | `ros2 launch rm_driver rm_75_driver.launch.py` | `ros2 launch rm_driver rm_75_driver.launch.py` |
| 2 · 机械臂转发 | `python3 hardware/arm_direct_publisher.py --right` | `python3 hardware/arm_direct_publisher.py` |
| 3 · 工具端 RS485 | `python3 hardware/ghand_modbus_relay.py --gen 3 --suffix _right --slave-id 50` | `python3 hardware/ghand_modbus_relay.py --gen 3 --slave-id 49` |
| 4 · 直驱面板 | `python3 scripts/control_rmg_right_gui_direct.py` | `python3 scripts/control_rmg_left_gui_direct.py` |

工具端模式下，右手使用 `/tmp/ghand_tty_right`，左手使用 `/tmp/ghand_tty`。如果面板无法连接，请检查转发进程、虚拟串口、工具端供电和从站地址。

## 机械臂同步与限速

手动控制和自动回放都受机械臂同步开关控制。关闭同步会停止发布新的机械臂目标，不会撤回已发送的指令，也不控制灵巧手。转发程序需要在最近 0.5 秒内收到包含 joint_1 至 joint_7 的关节反馈。恢复同步时，从实测位置开始限速。

直驱面板的实机臂速百分比以组合 URDF 中的 3.14 rad/s 为基准。默认 100 Hz、50% 时，每个关节每次最多变化 0.0157 rad。自动抓取还受各动作阶段的速度上限约束。普通回放面板按每秒 60 步换算速度。

限速只作用于发布的目标位置。低速下动作可能在原定时间内无法到位，运行定时演示前请重新核对各阶段的到位情况。

## 其他示例与外部依赖

- **六按钮按压演示**使用 [工业演示面板](../scripts/control_rmg_industrial_demo.py) 替代右手直驱面板。先核对 [按压位置与力阈值](../config/industrial_demo_poses.txt)。面板默认选择 EtherCAT，可跳过终端 3。使用工具端 RS485 时需启动终端 3 并选择 Bridge。
- **右手虚实同步**可在右手仿真命令后添加 `--enable-ros2`，发布 `/sim/joint_states`。原示例使用的 `hw_bridge.py` 未随仓库提供。
- **右手自适应抓取**依赖 `~/GHand-Python-SDK/src/adaptive-grasp` 和外部脚本 `~/py/adaptive_grasp_ros2.py`。
- **独立右手 ros2_control** 使用 [启动文件](../launch/ghand5_right.launch.py) 和 [硬件描述](../urdf/ghand5_right_hardware.urdf.xacro)，另需安装 `ghand-ros2` 相关包。
