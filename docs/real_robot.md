# Real robot

[Home](../README.md) · [简体中文](real_robot.zh.md)

Direct control does not require Isaac Lab.

> Verify power, device addresses, limits and emergency stop access. Clear the workspace and reteach the example poses for your installation before testing individual moves at low speed. Hand sliders can move the hand even when arm synchronization is off.

## Choose a connection

- The [arm publisher](../hardware/arm_direct_publisher.py) forwards control files to the RealMan ROS 2 driver.
- For tool-port RS485, the [Modbus relay](../hardware/ghand_modbus_relay.py) connects a virtual serial port to the controller through ROS 2.
- For USB to RS485, use a panel that supports a direct SDK connection and check serial port permissions.
- For EtherCAT, configure the network interface and SDK for the industrial demo. Skip the relay.

## Install drivers and SDK

The reference setup uses RealMan ROS 2 driver 1.7.0. Follow the [upstream instructions](https://github.com/RealManRobot/ros2_rm_robot) for ROS 2 Humble, driver libraries and build dependencies. The branch below may change over time.

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/rmg_ws/src
cd ~/rmg_ws/src
git clone -b humble https://github.com/RealManRobot/ros2_rm_robot.git
```

Before building, edit `rm_driver/config/rm_75_config.yaml`. Set `arm_ip` to the controller address and `udp_ip` to the receiving PC address. Check `udp_hand` if using tool-port hand feedback.

```bash
cd ~/rmg_ws
colcon build --packages-select rm_ros_interfaces
source install/setup.bash
colcon build
```

For SDK panels, install the [GHand Python SDK](https://github.com/gli-sdk/GHand-Python-SDK) and verify imports in the panel environment.

```bash
python3 -c "import ghand, tkinter, yaml"
```

## Start the arm and hand

Use one terminal per process. In each terminal, run the following first.

```bash
source /opt/ros/humble/setup.bash
source ~/rmg_ws/install/setup.bash
cd "$HOME/RMGhand"
```

Follow one column in order. This example uses a third-generation controller and tool-port RS485. Match `--gen` and `--slave-id` to your devices.

| Terminal | Right | Left |
| --- | --- | --- |
| 1 · Driver | `ros2 launch rm_driver rm_75_driver.launch.py` | `ros2 launch rm_driver rm_75_driver.launch.py` |
| 2 · Publisher | `python3 hardware/arm_direct_publisher.py --right` | `python3 hardware/arm_direct_publisher.py` |
| 3 · Tool RS485 | `python3 hardware/ghand_modbus_relay.py --gen 3 --suffix _right --slave-id 50` | `python3 hardware/ghand_modbus_relay.py --gen 3 --slave-id 49` |
| 4 · Panel | `python3 scripts/control_rmg_right_gui_direct.py` | `python3 scripts/control_rmg_left_gui_direct.py` |

If connection fails, check the relay, tool power, slave address and virtual port (`/tmp/ghand_tty_right` for right or `/tmp/ghand_tty` for left).

## Arm synchronization and speed

The arm synchronization switch applies to manual control and replay. Turning it off stops new arm commands. It does not cancel commands already sent or control the hand. The publisher requires feedback for joint_1 through joint_7 within the last 0.5 seconds. Motion resumes from the measured pose.

Direct panels use the combined URDF velocity limit of 3.14 rad/s as 100%. At 100 Hz and 50%, each joint target changes by at most 0.0157 rad per update. Automatic grasp stages can impose lower caps. Standard replay panels use 60 steps per second to convert their per-step limits.

This limits commanded positions only. At lower speeds, motions can take longer than the scheduled intervals. Verify arrival at each stage before running timed demos.

## Optional workflows

- For the six-button [industrial demo](../scripts/control_rmg_industrial_demo.py), replace the right-hand panel in terminal 4. Check [poses and force thresholds](../config/industrial_demo_poses.txt) first. EtherCAT is the default. For RS485, start terminal 3 and select Bridge.
- Add `--enable-ros2` to the right-hand simulator to publish `/sim/joint_states`. The external `hw_bridge.py` is not included.
- Right-hand adaptive grasp requires `~/GHand-Python-SDK/src/adaptive-grasp` and `~/py/adaptive_grasp_ros2.py`.
- The standalone [ros2_control launch file](../launch/ghand5_right.launch.py) and [hardware description](../urdf/ghand5_right_hardware.urdf.xacro) require external `ghand-ros2` packages.
