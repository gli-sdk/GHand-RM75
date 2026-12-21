# GHand-RM75

**English** | [简体中文](README.zh.md)

Pick and place objects with a seven-axis RealMan RM75-B arm and a left or right GHand 5. Adjust joints, record movements and replay trajectories in Isaac Lab, or control the physical arm and hand from a desktop panel.

[Simulation](docs/simulation.md) · [Real robot](docs/real_robot.md) · [Models and trajectories](docs/models.md)

## Real-world demo

![RM75-B and GHand 5 grasp, lift and return a water bottle](demo/rm75-grasp.gif)

3.5× preview

## Choose a starting point

| Goal | What you need | Start here |
|---|---|---|
| Inspect the assembly | URDF or USD viewer | [Right URDF](urdf/RMGhand.urdf) · [Left URDF](urdf/RMGhand_left.urdf) · [USD](usd/) |
| Simulate a grasp | NVIDIA RTX GPU, Isaac Sim 5.1.0, Isaac Lab 2.3.2 | [Run the simulation](docs/simulation.md) |
| Operate hardware | RM75-B, GHand 5, ROS 2 Humble and device drivers | [Connect and control](docs/real_robot.md) |
| Import taught motions | Arm trajectory and hand keyframes | [Convert recordings](docs/models.md) |

## Quick start

The examples use Ubuntu 22.04. The repository includes the USD models, so you can skip URDF conversion.

```bash
git clone https://gitee.com/glitech/ghand_rm75.git "$HOME/RMGhand"
cd "$HOME/RMGhand"
```

### Preview the right-hand simulation

Follow the [simulation guide](docs/simulation.md) to prepare the Python 3.11 environment. No robot or ROS 2 installation is required.

> **Before starting simulation**, close the hardware panels and stop `arm_direct_publisher.py`. Simulation and hardware share control files.

```bash
cd "$HOME/RMGhand"
conda activate isaaclab_stable
python -u scripts/run_rmg_pick_place.py --mode gui
```

Once the scene loads, open the control panel in a second terminal. Move a slider and check that the corresponding joint follows it.

```bash
cd "$HOME/RMGhand"
conda activate isaaclab_stable
python scripts/control_rmg_gui.py
```

### Connect the hardware

The diagram shows communication links only. With tool-port RS485, the hand communicates through the arm controller.

```text
PC ── ROS 2 / rm_driver ── RM75-B ── RS485 ── GHand 5
PC ── USB / RS485 ─────────────────────────── GHand 5
PC ── EtherCAT ────────────────────────────── GHand 5
```

Choose one hand connection in the [hardware guide](docs/real_robot.md). Check the emergency stop and clear the workspace before startup. Direct control panels can move the fingers even when arm synchronization is off.

## Related repositories

- [GHand Python SDK](https://github.com/gli-sdk/GHand-Python-SDK) · Hand control and feedback
- [GHand Assets](https://github.com/gli-sdk/GHand-Assets) · Hand models and meshes
- [RealMan ROS 2](https://github.com/RealManRobot/ros2_rm_robot) · Arm driver and message interfaces

## Contributing

Issues and pull requests are welcome. Include your environment, hand model and side, reproduction steps and logs. For hardware issues, specify the controller generation and connection type.

## Contact

For product and business inquiries, contact [info@glitech.com](mailto:info@glitech.com).

## License

Original code in GHand-RM75 is licensed under the [Apache License 2.0](LICENSE). Refer to the respective licenses for third-party code and model assets.
