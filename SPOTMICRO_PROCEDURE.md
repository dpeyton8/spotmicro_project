# SPOTMICRO_PROCEDURE

This procedure starts the full SpotMicro MuJoCo simulation, RViz visualization,
motion controller, and keyboard command interface on Ubuntu 22.04 with ROS 2
Humble. It uses the existing Cometyang ROS 2 packages; it does not connect to
the physical robot.

## Before starting

From the repository root, confirm the workspace has already been built:

```bash
cd ~/Documents/spotmicro_project
```

The launch scripts below expect `mike_mujoco_ws/.venv` and
`mike_mujoco_ws/install` to exist. If the workspace has not been installed and
built yet, follow [docs/INSTALL_AND_RUN_MIKE_MUJOCO.md](docs/INSTALL_AND_RUN_MIKE_MUJOCO.md)
first.

Open three terminals in the same ROS environment/network. Start the terminals
in order and leave Terminals 1 and 2 running.

## Terminal 1 — MuJoCo and RViz

```bash
cd ~/Documents/spotmicro_project
./scripts/start_spotmicro_sim.sh
```

This starts the full-robot MuJoCo viewer and RViz together.

## Terminal 2 — Motion controller

```bash
cd ~/Documents/spotmicro_project
./scripts/start_spotmicro_motion.sh
```

This starts the controller in standalone simulation mode, disables the LCD,
and prevents it from publishing competing TF transforms.

## Terminal 3 — Keyboard commands

```bash
cd ~/Documents/spotmicro_project/mike_mujoco_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch spot_micro_keyboard_command keyboard_command_launch.py
```

Use the keyboard-command prompt in Terminal 3:

- `stand` — command the robot to stand.
- `idle` — command the sitting/idle pose.
- `walk` — enter walking mode; follow the on-screen key instructions.
- `quit` — exit the keyboard command node.

Start with `stand` and verify the simulated robot responds correctly. Only test
walking when the robot has clear space and you are ready to stop it. Do not send
these commands to the physical robot using this simulation procedure.

## Stop the simulation

Press `Ctrl+C` in Terminal 3, then Terminal 2, then Terminal 1. If a launch
process remains, from another terminal run:

```bash
cd ~/Documents/spotmicro_project
./scripts/stop_spotmicro.sh
```

Do not start a second MuJoCo/RViz launch while the first is running; duplicate
simulation or robot-state-publisher processes can publish competing transforms.

## Existing run instructions

The two startup scripts and installation notes are also documented in
[docs/INSTALL_AND_RUN_MIKE_MUJOCO.md](docs/INSTALL_AND_RUN_MIKE_MUJOCO.md).
The expanded terminal commands have also appeared in
[HANDOFF_FOR_MEMBERS.md](HANDOFF_FOR_MEMBERS.md). This file gathers the full
three-terminal procedure in one place.
