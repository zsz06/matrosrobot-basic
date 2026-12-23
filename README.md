# MatrosRobot

An affordable, modular mobile-manipulation platform for teaching, prototyping and robotics research, built around the full “perception — decision — execution” pipeline.

This repository hosts the showcase landing page for the MatrosRobot platform: an entry-level **Basic** edition and a high-end **Pro Research** edition, with hardware overview, learning manuals and end-to-end algorithm demos.

## What is included

- **MatrosRobot Basic**
  - Mecanum-wheel and differential-drive chassis variants with swappable top payload.
  - Low-level motor control, keyboard remote control, odometry–IMU fusion, SLAM/Nav2 navigation, obstacle avoidance, patrol inspection, desktop arm control and mobile manipulation demos.
- **MatrosRobot Pro**
  - Research-oriented mobile-manipulation and embodied-AI cases: gravity compensation, impedance control, visual TF-IK grasping, MuJoCo position-output RL, PPO, ACT imitation learning, VLA, RUA benchmark, AI drawing, teleoperation, point-LIO mapping, omnidirectional kinematics and Nav2 controller comparison.

## Documentation & Manuals

The Basic edition manuals are stored under `docs/`:

- `docs/0.说明介绍/` — Product introduction (`MatrosRobot产品说明介绍.docx` / `.pdf`).
- `docs/1.开发文档/` — Development manuals:
  - `智能机器人开发0（开发环境搭建）.pdf` — Environment setup: Jetson Orin Nano / Ubuntu, SDK Manager, CUDA, cuDNN, TensorRT and the ROS 2 Jazzy workspace.
  - `智能机器人开发1（移动平台）.pdf` — MatrosCar differential-drive platform: chassis structure and sensor selection, URDF export, embedded control board, STM32 low-level motion control, ROS 2 perception, SLAM mapping and Nav2 navigation.
  - `智能机器人开发2（机械臂与组合系统）.pdf` — MatrosArm and combined mobile-manipulation system: arm structure and motor selection, joint initialization, inverse-kinematics solving, camera calibration, color detection, visual grasping and track-and-grasp mobile manipulation.

## Run the page locally

The page is a single self-contained `index.html` with all images and videos under `assets/`. No build step or external dependency is required.

- Open `index.html` directly in a browser, or
- Serve locally:

```bash
python -m http.server 8000
# then visit http://localhost:8000
```

## Publish with GitHub Pages

1. Create an empty repository on GitHub (do not initialize it with a README).
2. Push this folder (`index.html`, `assets/`, `cards/`) to the `main` branch root.
3. Repository **Settings → Pages**: Source = **Deploy from a branch**, branch = `main`, folder = `/ (root)`, then save.
4. The page is published at `https://<your-username>.github.io/<repository-name>/`.

## Author

Sizhuo Zhang
