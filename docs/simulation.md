# Simulation

[Home](../README.md) · [简体中文](simulation.zh.md)

The right-hand example loads the bundled [USD model](../usd/v2/RMGhand.usda). Keep the mesh, URDF and USD directories together.

> Close hardware panels and stop `arm_direct_publisher.py` first. Simulation and hardware share `/tmp/rmg_control.json` for the right hand and `/tmp/rmg_left_control.json` for the left. Use only one panel per control file.

## 1. Get the project

```bash
git clone https://gitee.com/glitech/ghand_rm75.git "$HOME/RMGhand"
cd "$HOME/RMGhand"
```

Scripts locate bundled models and configuration relative to their own files. If you clone elsewhere, use your checkout directory in place of `~/RMGhand` in the commands below.

## 2. Prepare the environment

The reference setup uses Ubuntu 22.04, Python 3.11, Isaac Sim 5.1.0, Isaac Lab 2.3.2 and an NVIDIA RTX GPU. Follow the [Isaac Lab installation guide](https://isaac-sim.github.io/IsaacLab/v2.3.2/source/setup/installation/index.html). These examples use a Conda environment named `isaaclab_stable`. The panel requires Tkinter and PyYAML.

```bash
conda activate isaaclab_stable
python -c "import isaacsim, isaaclab, yaml, tkinter"
```

## 3. Run the right-hand example

Start the simulator in terminal A.

```bash
cd "$HOME/RMGhand"
conda activate isaaclab_stable
python -u scripts/run_rmg_pick_place.py --mode gui
```

Wait for the scene to load, then open the panel in terminal B.

```bash
cd "$HOME/RMGhand"
conda activate isaaclab_stable
python scripts/control_rmg_gui.py
```

Move a slider to check joint motion. To try a grasp, hold the bottle fixed, move the hand beside it, enable force control and gradually close the fingers. Release the bottle constraint and lift the arm. Watch whether the bottle follows the hand. Select **Open Hand** to release it.

To replay the [right-hand recording](../config/rmg_recording.json), close both programs and run this in terminal A.

```bash
python -u scripts/run_rmg_pick_place.py --mode auto
```

## Left-hand replay

Run the following from the project root in the simulation environment. The script uses a [separate model](../usd/RMGhand_left/RMGhand_left.usda) and recording.

```bash
python -u scripts/run_rmg_left_pick_place.py --mode auto
```

The [left-hand tracking panel](../scripts/control_rmg_left_gui.py) can send simulated positions to a physical hand through the SDK. Leave it closed for simulation-only playback.
