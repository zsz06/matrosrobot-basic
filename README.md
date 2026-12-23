# MatrosRobot

An affordable, modular mobile-manipulation platform for teaching, prototyping and robotics research, built around the full “perception — decision — execution” pipeline.

## Repository layout

```
matrosrobot/
├── 0.说明介绍/      # Product introduction
├── 1.开发文档/      # Development manuals
├── website/        # Showcase webpage bundle (index.html + assets/ + cards/)
└── README.md
```

## Showcase webpage

The landing page for the Basic edition and the Pro Research edition is packaged as a single bundle in the `website/` directory, placed at the same level as the manual folders.

- Online (GitHub Pages): https://zsz06.github.io/matrosrobot/website/
- Local preview: open `website/index.html` directly in a browser, or serve it locally:

```bash
cd website
python -m http.server 8000
# then visit http://localhost:8000
```

## Manuals (first-level directories)

- `0.说明介绍/` — Product introduction (`MatrosRobot产品说明介绍.docx` / `.pdf`).
- `1.开发文档/` — Development manuals:
  - `智能机器人开发0（开发环境搭建）.pdf` — Environment setup: Jetson Orin Nano / Ubuntu, SDK Manager, CUDA, cuDNN, TensorRT and the ROS 2 Jazzy workspace.
  - `智能机器人开发1（移动平台）.pdf` — MatrosCar differential-drive platform: chassis structure and sensor selection, URDF export, embedded control board, STM32 low-level motion control, ROS 2 perception, SLAM mapping and Nav2 navigation.
  - `智能机器人开发2（机械臂与组合系统）.pdf` — MatrosArm and combined mobile-manipulation system: arm structure and motor selection, joint initialization, inverse-kinematics solving, camera calibration, color detection, visual grasping and track-and-grasp mobile manipulation.

## What is included

- **MatrosRobot Basic**
  - Mecanum-wheel and differential-drive chassis variants with swappable top payload.
  - Low-level motor control, keyboard remote control, odometry–IMU fusion, SLAM/Nav2 navigation, obstacle avoidance, patrol inspection, desktop arm control and mobile manipulation demos.
- **MatrosRobot Pro**
  - Research-oriented mobile-manipulation and embodied-AI cases: gravity compensation, impedance control, visual TF-IK grasping, MuJoCo position-output RL, PPO, ACT imitation learning, VLA, RUA benchmark, AI drawing, teleoperation, point-LIO mapping, omnidirectional kinematics and Nav2 controller comparison.

## Author

Sizhuo Zhang
