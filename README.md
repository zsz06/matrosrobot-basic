# MatrosRobot Basic

An affordable, modular mobile-manipulation platform for teaching, prototyping and robotics research, built around the full “perception — decision — execution” pipeline. This repository is the **Basic** edition; the Pro Research edition will be maintained in a separate repository.

## Repository layout

```
matrosrobot-basic/
├── 0.product-introduction/          # Product introduction
├── 1.development-manuals/          # Development manuals
├── 2.matroscar_basic_ws_ros2/     # ROS 2 workspace (matroscar_ws, diff-drive stable 26.6.10)
├── website/                        # Showcase webpage bundle (index.html + assets/ + cards/)
└── README.md
```

## Showcase webpage

The landing page is packaged as a single bundle in the `website/` directory, placed at the same level as the manual folders.

- Online (GitHub Pages): https://zsz06.github.io/matrosrobot-basic/website/
- Local preview: open `website/index.html` directly in a browser, or serve it locally:

```bash
cd website
python -m http.server 8000
# then visit http://localhost:8000
```

## Manuals (first-level directories)

- `0.product-introduction/` — Product introduction (`MatrosRobot产品说明介绍.docx` / `.pdf`).
- `1.development-manuals/` — Development manuals:
  - `智能机器人开发0（开发环境搭建）.pdf` — Environment setup: Jetson Orin Nano / Ubuntu, SDK Manager, CUDA, cuDNN, TensorRT and the ROS 2 Jazzy workspace.
  - `智能机器人开发1（移动平台）.pdf` — MatrosCar differential-drive platform: chassis structure and sensor selection, URDF export, embedded control board, STM32 low-level motion control, ROS 2 perception, SLAM mapping and Nav2 navigation.
  - `智能机器人开发2（机械臂与组合系统）.pdf` — MatrosArm and combined mobile-manipulation system: arm structure and motor selection, joint initialization, inverse-kinematics solving, camera calibration, color detection, visual grasping and track-and-grasp mobile manipulation.

## ROS 2 workspace

`2.matroscar_basic_ws_ros2/matroscar_ws/` is the upper-layer ROS 2 workspace for the Basic differential-drive platform (stable build 26.6.10). It contains 15 packages under `src/` together with root launch files:

- Base chassis: `matroscar_base_py`, `matroscar_description`, `matroscar_navigation2`, `odometry_py`, `imu_filter_py`, `keyboard_control_py`
- Perception & vision: `ldlidar`, `slam_mapping`, `camera_py`, `camera_application_py`, `vision_navigation_py`
- Inspection & arm: `matroscar_inspection_py`, `matrosarm_base_py`, `matrosarm_caculate_py`, `matrosarm_application_py`

Only source (`src/`), launch, config, maps and meshes are committed; colcon `build/`, `install/`, `log/` and Python cache are generated locally and ignored by `.gitignore`. Rebuild with `colcon build` inside `matroscar_ws`.

## What is included

- **MatrosRobot Basic**
  - Mecanum-wheel and differential-drive chassis variants with swappable top payload.
  - Low-level motor control, keyboard remote control, odometry–IMU fusion, SLAM/Nav2 navigation, obstacle avoidance, patrol inspection, desktop arm control and mobile manipulation demos.
- **MatrosRobot Pro** (separate repository)
  - Research-oriented mobile-manipulation and embodied-AI cases: gravity compensation, impedance control, visual TF-IK grasping, MuJoCo position-output RL, PPO, ACT imitation learning, VLA, RUA benchmark, AI drawing, teleoperation, point-LIO mapping, omnidirectional kinematics and Nav2 controller comparison.

## Author

Sizhuo Zhang
