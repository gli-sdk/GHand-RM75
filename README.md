# RMGhand — RM75-B 机械臂 + GHand5 灵巧手

RM75-B 七自由度机械臂 + GHand5 灵巧手（左右手）的**仿真（Isaac Lab / Isaac Sim）**与**实机（真机）**一体化控制项目。

- **机械臂**：RM75-B，7 轴（`joint_1` ~ `joint_7`），RealMan 示教/驱动体系。
- **灵巧手**：GHand5，13 个主动关节 + 5 个被动 DIP 关节（约 18 自由度），支持 RS485 / EtherCAT 两种通讯。
- **仿真**：基于 Isaac Lab 2.3.2 / Isaac Sim 5.1.0（conda 环境 `isaaclab_stable`），支持 URDF→USD 转换与 GUI 抓取演示。
- **实机**：多个子项目，覆盖「虚实同步」「左手跟随」「滑块直驱」「工业自动演示」「独立手 ros2_control」等。

> **路径约定**：本文所有 `~/...` 均指当前用户的家目录（`~` 会自动展开成你自己的用户名，等价于 `/home/<你的用户名>`）。作者本机用户名为 `gl`，他人复现时直接用自己的路径即可，无需照抄 `gl`。**注意**：源码文件里仍写死 `/home/gl`，clone 后需批量替换，见第 9 节。

---

## 1. 环境要求

| 项目 | 要求 |
|---|---|
| 操作系统 | Ubuntu 22.04 LTS |
| Python | 3.11（conda 环境 `isaaclab_stable`） |
| Isaac Sim / Isaac Lab | 5.1.0 / 2.3.2（仿真） |
| ROS2 | Humble（仅实机机械臂驱动） |
| GPU | NVIDIA RTX 系列，显存 ≥ 8 GB（仿真） |
| 显卡驱动 | ≥ 535（仿真） |
| 磁盘空间 | ≥ 30 GB |
| 实机硬件 | RM75-B 机械臂 + GHand5 灵巧手 |

> 仅做仿真：无需 ROS2 / 实机硬件；仅做实机：无需 GPU / Isaac 环境。

---

## 2. 目录结构

```
RMGhand/
├── config/        # 姿态/关键帧、录制轨迹、示教转换脚本
├── hardware/      # 实机桥接脚本（机械臂直发、手 RS485 relay）
├── launch/        # ROS2 launch（独立 GHand5 右手 ros2_control，备用）
├── meshes/        # 机械臂 STL、灵巧手网格（左右手）、水瓶 usda
├── scripts/       # 主入口：URDF 构建、USD 转换、GUI 控制、仿真演示
├── urdf/          # 机械臂/手/合并 URDF + ros2_control xacro
└── usd/           # 转换好的 Isaac Sim USD 资产
```

---

## 3. 硬件与关节命名

### 3.1 机械臂（RM75-B，7 DOF）

关节名 `joint_1` … `joint_7`，对应连杆 `link_1` … `link_7` + `base_link`。

### 3.2 灵巧手（GHand5）

| 类别 | 关节名（本项目 URDF/仿真） | GHand SDK 枚举 |
|---|---|---|
| 拇指 | `thumb_mcp` `thumb_tmc_fe` `thumb_tmc_aa` `thumb_tmc_ps` | `THUMB_MCP` `THUMB_TMC_FE` `THUMB_TMC_AA` `THUMB_TMC_PS` |
| 食指 | `index_pip` `index_mcp` `ff_mcp_aa` | `FF_PIP` `FF_MCP` `FF_MCP_AA` |
| 中指 | `middle_pip` `middle_mcp` | `MF_PIP` `MF_MCP` |
| 无名指 | `ring_pip` `ring_mcp` | `RF_PIP` `RF_MCP` |
| 小指 | `little_pip` `little_mcp` | `LF_PIP` `LF_MCP` |
| 被动 DIP | `index_dip` `middle_dip` `ring_dip` `little_dip` `thumb_ip` | —（被动，`dip = 0.67 × pip` 联动） |

- 主动关节 13 个，被动 DIP 5 个，URDF 合计约 18 关节。
- 左右手镜像；右手 `ff_mcp_aa` / 左手 `index_mcp_aa` 为食指外展关节。

---

## 4. 安装

### 4.1 仿真环境（Isaac Sim + Isaac Lab）

```bash
# 创建 conda 环境
conda create -n isaaclab_stable python=3.11 -y
conda activate isaaclab_stable

# 安装 Isaac Sim / Isaac Lab
pip install isaacsim==5.1.0
pip install isaaclab==2.3.2

# 验证
python -c "import isaacsim; print('Isaac Sim OK')"
python -c "import isaaclab; print('Isaac Lab OK')"
```

> 仿真启动方式：`conda activate isaaclab_stable` 后，用 `python xxx.py`（或 `isaaclab -p xxx.py`）运行脚本。

### 4.2 机械臂 ROS2 官方包（实机，`~/rmg_ws`）

机械臂 ROS2 驱动来自睿尔曼官方，**无需随本仓库上传**，复现时拉官方 + 少量本地修改即可。灵巧手不走 ros2_control，而是由 GHand SDK 直接控制（RS485/EtherCAT），因此 `rmg_ws` 里的 `ghand-ros2`、`ghand_assets`、`SOEM` 等手相关包**本方案未使用，无需安装**。

| 包 | 来源 | 版本 | 本地修改 |
|---|---|---|---|
| `ros2_rm_robot`（含 `rm_driver`/`rm_bringup`/`rm_description`/`rm_ros_interfaces`/`rm_moveit2` 等） | 睿尔曼官方 RealMan | **1.7.0** | 仅 `rm_driver/config/rm_75_config.yaml`（见下） |

```bash
# 0. 构建工作空间
mkdir -p ~/rmg_ws/src && cd ~/rmg_ws/src

# 1. 拉取睿尔曼官方机械臂包
#    humble 分支 = Ubuntu 22.04 + ROS2 Humble（版本 1.7.0，控制器 1.7.3）
git clone -b humble https://github.com/RealManRobot/ros2_rm_robot.git
#    或 Gitee 镜像（国内更快）：
#    git clone -b humble https://gitee.com/RealManRobot/ros2_rm_robot.git
#    （其他 ROS2 发行版对应分支：foxy / jazzy）

# 2. 安装依赖（ROS2 / MoveIt2 / 驱动库）
cd ~/rmg_ws/src/ros2_rm_robot/rm_install/scripts && sudo bash ros2_install.sh
cd ~/rmg_ws/src/ros2_rm_robot/rm_install/scripts && sudo bash moveit2_install.sh
cd ~/rmg_ws/src/ros2_rm_robot/rm_driver/lib     && sudo bash lib_install.sh

# 3. 编译
cd ~/rmg_ws
colcon build --packages-select rm_ros_interfaces
source install/setup.bash
colcon build
```

**机械臂唯一的本地修改** —— 编辑 `src/ros2_rm_robot/rm_driver/config/rm_75_config.yaml`：

```yaml
arm_ip: "192.168.1.18"     # 机械臂实际 IP（TCP）
udp_ip: "192.168.1.10"     # 本机 IP（UDP 主动上报）
udp_hand: true             # 使能灵巧手 UDP 上报（工具端）
# 其余保持官方默认
```

### 4.3 灵巧手 SDK（实机）

灵巧手由 GHand SDK 直接控制（不走 ros2_control），克隆到 `~/GHand-Python-SDK` 并确保 `import ghand` 可用。

- **RS485**：USB 直连，或经本仓库 `hardware/ghand_modbus_relay.py` 桥接（工具端）。
- **EtherCAT**：免 relay，见 5.6。

### 4.4 外部资产

| 资产 | 路径 | 说明 |
|---|---|---|
| RM75-B 源 URDF | `~/RM75-B/urdf/RM75-B.urdf` | 臂源 URDF（仿真生成用） |
| GHand5 网格 | 已随仓库 `meshes/` 提供 | 手 STL（左右手），无需额外下载 |

> 自研实机桥接脚本已收编到 `hardware/`（`arm_direct_publisher.py` 机械臂直发、`ghand_modbus_relay.py` 手 RS485 relay）。

---

## 5. 快速开始

> 以下命令可直接复制执行；路径中的 `~` 会自动展开为你的家目录，含义见开头「路径约定」。

### 5.1 外部依赖准备（实机必需）

实机启动前需先具备：`~/rmg_ws`（ROS2 工作空间，已编译，见 4.2）。臂/手桥接脚本在本仓库 `hardware/` 下。PICO 遥操另需 `~/RM75_GHand5_PICO/RMGhand`。

### 5.2 纯仿真（右手抓取）

```bash
conda activate isaaclab_stable

# 1. 生成/转换资产（首次）
python3 ~/RMGhand/scripts/build_rmg_urdf.py
python ~/RMGhand/scripts/convert_urdf_to_usd.py --headless

# 2. 启动仿真
python -u ~/RMGhand/scripts/run_rmg_pick_place.py --mode gui 

# 3. 启动控制 GUI
python3 ~/RMGhand/scripts/control_rmg_gui.py
```

### 5.3 实机 — 左手

```bash
# 1. 机械臂驱动
source ~/rmg_ws/install/setup.bash
ros2 launch rm_driver rm_75_driver.launch.py

# 2. 机械臂直发（左手不带 --right）
source ~/rmg_ws/install/setup.bash
python3 hardware/arm_direct_publisher.py

# 3. 左手 relay（RS485）
python3 hardware/ghand_modbus_relay.py --gen 3

# 4. 给工具端供电（灵巧手供电，data 为电压档位）
ros2 topic pub --once /rm_driver/set_tool_voltage_cmd std_msgs/msg/UInt16 "data: 3"
ros2 topic echo /rm_driver/set_tool_voltage_result

# 5. 左手 GUI
python3 ~/RMGhand/scripts/control_rmg_left_gui_direct.py
```

### 5.4 实机 — 右手

```bash
# 1. 机械臂驱动
source ~/rmg_ws/install/setup.bash
ros2 launch rm_driver rm_75_driver.launch.py

# 2. 机械臂直发（右手带 --right）
python3 hardware/arm_direct_publisher.py --right

# 3. 右手 relay
python3 hardware/ghand_modbus_relay.py --gen 3 --suffix _right --slave-id 50

# 4. 右手 GUI
python3 ~/RMGhand/scripts/control_rmg_right_gui_direct.py
```

### 5.5 实机 — 工业自动演示（六按钮循环按压）

```bash
# 1. 机械臂驱动
source ~/rmg_ws/install/setup.bash
ros2 launch rm_driver rm_75_driver.launch.py

# 2. 机械臂直发
python3 hardware/arm_direct_publisher.py --right

# 3. 右手 relay ← 只有 RS485 需要
python3 hardware/ghand_modbus_relay.py --gen 3 --suffix _right --slave-id 50

# 4. GUI
python3 ~/RMGhand/scripts/control_rmg_industrial_demo.py
```

### 5.6 实机 — EtherCAT 模式（后续，免 relay）

```bash
# 1. 机械臂驱动
source ~/rmg_ws/install/setup.bash
ros2 launch rm_driver rm_75_driver.launch.py

# 2. 机械臂直发
python3 hardware/arm_direct_publisher.py --right

# 3. 不需要 relay

# 4. GUI（在 GUI 里切换到 EtherCAT 模式）
python3 ~/RMGhand/scripts/control_rmg_industrial_demo.py
```

### 5.7 实机 — PICO / 数据手套遥操

```bash
# 启动遥操（外部项目）
cd ~/RM75_GHand5_PICO/RMGhand && python3 scripts/teleop_gui.py

# 停止遥操
bash ~/RM75_GHand5_PICO/RMGhand/scripts/kill_all_teleop.sh
```

---

## 6. 仿真详细说明（Isaac Lab / Isaac Sim）

### 6.1 生成 URDF

| 脚本 | 输出 | 说明 |
|---|---|---|
| [generate_separate_urdfs.py](scripts/generate_separate_urdfs.py) | `rm75b_arm.urdf`、`ghand5_right.urdf` | 从源 URDF 拆分臂/右手 |
| [generate_separate_urdfs_left.py](scripts/generate_separate_urdfs_left.py) | `ghand5_left.urdf` | 生成左手 |
| [build_rmg_urdf.py](scripts/build_rmg_urdf.py) | `RMGhand.urdf` | 臂 + 右手合并（`hand_mount` 固定关节） |
| [build_rmg_left_urdf.py](scripts/build_rmg_left_urdf.py) | `RMGhand_left.urdf` | 臂 + 左手合并 |

### 6.2 转换 USD

| 脚本 | 输入 → 输出 |
|---|---|
| [convert_urdf_to_usd.py](scripts/convert_urdf_to_usd.py) | `RMGhand.urdf` → `usd/` |
| [convert_urdf_to_usd_left.py](scripts/convert_urdf_to_usd_left.py) | `RMGhand_left.urdf` → `usd/` |
| [convert_urdf_to_usd_right.py](scripts/convert_urdf_to_usd_right.py) | `ghand5_right_fixed.urdf` → `usd/RMGhand_right/` |
| [convert_urdf_to_usd_left_hand_only.py](scripts/convert_urdf_to_usd_left_hand_only.py) | `ghand5_left.urdf` → `usd/RMGhand_left_hand_only/` |
| [convert_rmghand_right_usd.py](scripts/convert_rmghand_right_usd.py) | `RMGhand_right.urdf` → `usd/RMGhand_right_combined/` |

用法示例（右手合并版）：

```bash
conda activate isaaclab_stable
python ~/RMGhand/scripts/convert_urdf_to_usd.py --headless
```

### 6.3 抓取/放置（pick-and-place）演示

| 脚本 | 说明 |
|---|---|
| [run_rmg_pick_place.py](scripts/run_rmg_pick_place.py) | 右手抓取/放置演示（Isaac Lab） |
| [run_rmg_left_pick_place.py](scripts/run_rmg_left_pick_place.py) | 左手版本（独立控制/状态文件） |

```bash
conda activate isaaclab_stable
# 仿真 GUI 模式（配合 control_rmg_gui.py）
python -u ~/RMGhand/scripts/run_rmg_pick_place.py --mode gui --viz kit
```

场景/姿态/手型由 [config/pick_place_poses.yaml](config/pick_place_poses.yaml) 定义（`arm_poses`、`hand_poses`、`timings`）。

---

## 7. 实机详细说明（多个子项目）

实机侧按**控制架构**分成多个独立子项目，对应不同的脚本与通讯链路。

### 7.1 通讯链路总览

```
机械臂：  control.json ──▶ arm_direct_publisher.py ──▶ ROS2 ──▶ rm_driver ──▶ RM75-B
灵巧手：  3 种通路
  (a) Bridge PTY  /tmp/ghand_tty_right ──▶ relay ──▶ ROS2 ──▶ 工具端 RS485 ──▶ GHand5
  (b) SDK RS485   (USB 直连)
  (c) SDK EtherCAT
```

### 7.2 虚实同步遥操（右手，ROS2 桥接）

- 仿真：`run_rmg_pick_place.py --mode gui --enable-ros2`（发布 `/sim/joint_states` 60Hz，带臂/手分离速度限幅）。
- GUI：[control_rmg_gui.py](scripts/control_rmg_gui.py) 写 `/tmp/rmg_control.json`，仿真读 JSON 运动；真机经外部 `hw_bridge.py` 转发 ROS2 关节状态。
- GUI 特点：录制/自动回放、水瓶抓取、力控模式、**臂/手分离速度限制滑块**、「允许真机同步」总开关。

### 7.3 左手仿真跟随（SDK RS485）

- 仿真：`run_rmg_left_pick_place.py`；GUI：[control_rmg_left_gui.py](scripts/control_rmg_left_gui.py)。
- 数据流：`滑块 → JSON → 仿真运动 → GUI 轮询仿真状态(150ms) → SDK RS485 → 实手`，**实机完全跟随仿真关节位置**，滑块不直接发实机。
- 支持「Bridge / USB 直连」两种 RS485 模式。

### 7.4 滑块直驱 SDK + 仿真并行（双通道）

- [control_rmg_left_gui_direct.py](scripts/control_rmg_left_gui_direct.py)、[control_rmg_right_gui_direct.py](scripts/control_rmg_right_gui_direct.py)。
- 数据流：`滑块拖动 → 同时执行①写 JSON 给仿真、②调 SDK move_joints 直驱实机`，不再依赖轮询转发。
- 右手版额外集成：
  - **自适应抓取**（`~/GHand-Python-SDK/src/adaptive-grasp` + `~/py/adaptive_grasp_ros2.py`）。
  - 真机优先（`arm_direct_publisher` 真机位置，仿真兜底）。
  - 触觉力反馈、机械臂直驱写入 `control.json`。

### 7.5 工业自动演示（六按钮循环按压）

[control_rmg_industrial_demo.py](scripts/control_rmg_industrial_demo.py) —— 独立状态机演示：

```
Home(捕获当前位) → 中间位 → 手预设 → 循环:
  Pre-press[n] → Press[n](保持3s) → Lift(关节3微抬) → n+=1
n=6 后回到 n=1 继续循环
```

- 臂：`control.json → arm_direct_publisher.py → ROS2 → rm_driver`。
- 手：`Bridge 直写 PTY（Modbus）` 或 `SDK EtherCAT` 两种模式可切换。
- 中指按压采用「位置预塑形 → 固定力矩 + 触觉力反馈」，力阈值在 [industrial_demo_poses.txt](config/industrial_demo_poses.txt) 配置。

### 7.6 独立 GHand5 右手 ros2_control 驱动（可选/备用）

> 注：本方案实机未走这条 ros2_control 通路，手由 GHand SDK 直接控制；此 launch 依赖 `ghand-ros2` 包，仅作备用。

- [launch/ghand5_right.launch.py](launch/ghand5_right.launch.py) + [urdf/ghand5_right_hardware.urdf.xacro](urdf/ghand5_right_hardware.urdf.xacro)。
- 通过 `ghand_hardware_interface` 启动 `joint_state/status/tactile` broadcaster 与 `position / velocity / effort` controller。

```bash
# mock 硬件
ros2 launch ~/RMGhand/launch/ghand5_right.launch.py use_mock_hardware:=true
# 真实 EtherCAT
ros2 launch ~/RMGhand/launch/ghand5_right.launch.py profile:=ethercat_default ifname:=<网卡名>
```

### 7.7 低层 SDK 调试脚本

| 脚本 | 说明 |
|---|---|
| [test_hand_direct.py](scripts/test_hand_direct.py) | 绕过 GUI 直接 SDK 控手，排查 SDK/GUI 问题 |
| [hand_enable_test.py](scripts/hand_enable_test.py) | 尝试不同 mode register 使手 STOPPED→RUNNING |
| [hand_enable_test2.py](scripts/hand_enable_test2.py) | 测试 `get_joints()` 是否干扰 `move_joints` 使能 |

### 7.8 GUI 操作说明（各控制面板）

所有 GUI 均为 Tkinter 面板，核心操作是**拖动关节滑块**控制手臂/手指，顶部/各分区另有功能按钮。下面按面板列出控件与操作流程。

#### 7.8.1 虚实同步遥操（[control_rmg_gui.py](scripts/control_rmg_gui.py)）

| 区域 | 控件 | 作用 |
|---|---|---|
| 顶部 | `▶ 自动回放` / `■ 停止` / `⟳ 重新同步` | 回放录制轨迹 / 停止 / 重连同步 |
| 虚实同步 / ROS2 | `机械臂速度限制`、`灵巧手速度限制` 滑块 + `允许真机同步` 复选框 | 需仿真 `--enable-ros2` + `hw_bridge.py`；默认臂 0.02 / 手 0.005 rad/step，勾选后才允许真机运动 |
| 录制控制 | `● 开始录制` `■ 停止录制` `✕ 清除录制` | 录手动操作供回放 |
| 物体控制 | `固定水瓶` `释放水瓶` `重置水瓶` | 水瓶约束：固定 / 受重力 / 复位 |
| 姿态预设 | `Home` `Pregrasp` `Grasp` `Bottle Grasp` `Open Hand` `松手释放` | 一键到位姿态 |
| 抓握 | `力控模式` 复选框 + `Grip Tightness` 滑块 | 手指碰撞 / 夹紧力 |
| 只读 | `Passive DIP` | 被动关节实时显示 |

**典型抓瓶流程**（面板内「使用流程提示」同款）：

1. 默认已开力控（手指有碰撞检测，不会穿瓶）；滑块移臂到水瓶旁，Grip 闭合手指包住瓶身。
2. 点「释放水瓶」让瓶受重力，手指夹紧力托住瓶子。
3. 用臂部滑块提起水瓶。
4. 张开手：点「Open Hand」→ 自动关力控 → 手指立即张开。
5. 重新抓：勾选「力控模式」→ 再闭合手指。
6. 可「开始录制 → 停止录制 → 自动回放」复现整段动作。
7. 虚实同步时臂/手速度分开设置，手幅度小建议低速。

#### 7.8.2 左手仿真跟随（[control_rmg_left_gui.py](scripts/control_rmg_left_gui.py)）

- 面板控件与 7.8.1 基本相同，差异在数据流：`滑块 → JSON → 仿真运动 → GUI 读仿真状态(150ms) → SDK RS485 → 实机`，**实机完全跟随仿真**，滑块不直接发实机。
- 底部「ROS2 / 速度限制」区：`机械臂速度` / `灵巧手速度` 滑块、`允许真机同步(机械臂)` 复选框、`重连` 按钮，以及**手模式单选 `Bridge` / `USB直连`**（切换手的 RS485 通路）。
- 手断连时点「重连」。

#### 7.8.3 滑块直驱（[control_rmg_left_gui_direct.py](scripts/control_rmg_left_gui_direct.py) / [control_rmg_right_gui_direct.py](scripts/control_rmg_right_gui_direct.py)）

| 区域 | 控件 | 作用 |
|---|---|---|
| 顶部 | `▶ 自动抓取` / `■ 停止` | 按抓取/放置关键帧自动执行 |
| 抓取目标 | `📥 从当前滑块读取` `📂 从录制加载` `📄 从文件加载` | 把当前滑块位 / 录制 / 文件作为抓取目标关节角（°） |
| 硬件同步 | `机械臂真机同步` 复选框、`力控模式(抓握防穿模)` 复选框、`重连` | 开关真机、力控、重连手 |
| 仿真速度 | `仿真速度限制` 滑块（rad/step，默认 arm=0.10 / hand=0.08） | 越大越快 |
| 手部 | `✋ 张开手` `✊ 握紧手` | 手预设 |
| 物体/录制 | `固定/释放/重置水瓶`、`开始/停止/清除录制` | 同 7.8.1 |

- **直驱模式**：滑块拖动 → 同时①写仿真 JSON ②发 SDK 指令给实机；`Arm 滑块只控仿真，Hand 滑块同时控仿真+实机`。
- 右手版额外有 `抓取位1/2`、`放置位1/2` 复选框，以及**自适应抓取**、触觉力反馈。

#### 7.8.4 工业自动演示（[control_rmg_industrial_demo.py](scripts/control_rmg_industrial_demo.py)）

| 区域 | 控件 | 作用 |
|---|---|---|
| 演示控制 | `▶ 开始演示` `⏸ 暂停` `⏸ 当前位置暂停` `■ 结束演示` | 启动/暂停/结束状态机 |
| 保护 | `🔄 重连手` `🔧 解除保护` | 手断连重连 / 解除力矩保护 |
| 手部 | `✋ 张开手` `🤖 预设位` | 手预设 |
| 进度/日志 | 按压进度 + 日志区 | 实时进度 / 日志 |

- 演示流程（见 7.5）：`Home → 中间位 → 手预设 → 循环 Pre-press[n] → Press[n](保持3s) → Lift → n+=1`，n=6 后回到 n=1。
- 暂停：手张开、臂不动；恢复：手回预设后继续；停止：中间位 → Home。

---

## 8. 配置文件说明

| 文件 | 用途 |
|---|---|
| [pick_place_poses.yaml](config/pick_place_poses.yaml) | 场景（基座/桌面/球）、臂姿态 `home/pregrasp/lift/place`、手型 `open/pregrasp/grasp`、状态机时序 |
| [industrial_demo_poses.txt](config/industrial_demo_poses.txt) | 六按钮演示中间位/预按压位 + 力阈值 |
| `*.txt`（`grasp_target.txt`、`place_target.txt`、`intermediate_target.txt` 等） | 示教关节角（度）关键帧 |
| `rmg_recording.json` / `rmg_left_recording.json` | 录制轨迹（25 关节，`format_version 2`，`record_hz`、`sim_dt`） |
| [convert_teach_to_recording.py](config/convert_teach_to_recording.py) | RealMan 示教轨迹 → 录制格式（度→弧度、下采样/压缩） |
| [merge_arm_hand_recording.py](config/merge_arm_hand_recording.py) | 合并臂轨迹 + 手动画 |

> 录制轨迹 `joint_count = 25` = 7 臂关节 + 18 手关节（13 主动 + 5 被动 DIP）。

---

## 9. 常见问题（FAQ）

**Q：clone 后报「找不到文件 /home/gl/...」怎么办？**

源码（`scripts/`、`config/`、`launch/`、`urdf/`）里仍写死作者家目录 `/home/gl`，clone 后先执行下面的命令，把 `gl` 批量替换成你自己的用户名：

```bash
# 在仓库根目录执行（README 与 usd/ 转换产物不参与替换）
grep -rl '/home/gl' . --exclude-dir=.git --exclude-dir=usd --exclude=README.md \
    | xargs sed -i 's#/home/gl#/home/你的用户名#g'
```

`usd/` 下 `*.usda` / `config.yaml` 是转换产物，重新转换会覆盖，无需改；外部依赖（`~/rmg_ws`、`~/RM75-B`、`~/GHand-Python-SDK` 等）按第 4 节自行安装即可。

**Q：手指抖动或振荡怎么办？**

- 仿真中 `ff_mcp_aa` / `index_mcp` 恒用 position-teleport 而非 PD（`ff_mcp_aa` 惯量小易振荡，且是 `index_mcp` 的父关节），见 [run_rmg_pick_place.py](scripts/run_rmg_pick_place.py) 注释。
- 灵巧手关节幅度小、速度应低于机械臂，GUI 已把臂/手速度分开设置。

**Q：力控模式是什么？**

仿真 GUI 中手指有力控（碰撞/夹紧）开关；关闭时手指「自由传送」，会直接穿模。

**Q：被动 DIP 关节怎么控制？**

`dip = 0.67 × pip` 联动，只读不直接控制。

**Q：GHand5 EtherCAT 的 slave_offset / 网卡名怎么设？**

`slave_offset=0` 为单手直连网卡，`=1` 为接 hub 分支器；网卡名是 USB-MAC 生成（`enx...`），换 USB 口会变。

**Q：示教位姿文件里的角度单位是什么？**

`config/*.txt` 中的关节角单位为**度**，代码/录制格式中为**弧度**。

