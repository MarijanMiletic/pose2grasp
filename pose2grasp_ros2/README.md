# Pose2Grasp ROS 2

This project is a ROS 2 migration of the "Learning Object Grasping with an Adaptive Three-Finger Robotic Gripper by Observing People" thesis project.

## Overview

The system controls a UR5 robot with a Robotiq 3-finger gripper to replicate human grasps. It consists of three main nodes:
1.  **Pose Detector**: Classifies human hand grasp type (Basic, Wide, Pinch, Scissor) using OpenPose and XGBoost.
2.  **Object Detector**: Locates the object and determines its orientation using Open3D.
3.  **Grasp Executor**: Plans and executes the grasp on the robot.

## Prerequisites

-   Ubuntu 22.04
-   ROS 2 Humble
-   Python 3.10+
-   OpenPose (for full functionality)

## Installation

1.  Clone the repository:
    ```bash
    git clone <repo_url> pose2grasp_ros2
    cd pose2grasp_ros2
    ```

2.  Install dependencies:
    ```bash
    rosdep install --from-paths src --ignore-src -r -y
    pip install -r requirements.txt # (Create this if needed)
    ```

3.  Build:
    ```bash
    colcon build
    source install/setup.bash
    ```

## Usage

### Simulation
To launch the simulation with UR5 and the detector nodes:
```bash
ros2 launch pose2grasp_core simulation.launch.py
```

### Real Robot
To run on the real robot (requires UR driver):
```bash
ros2 launch pose2grasp_core pose2grasp.launch.py
```

## Docker
To build and run in Docker:
```bash
docker build -t pose2grasp .
docker run -it --rm pose2grasp
```

## Structure
-   `src/pose2grasp_core`: Core ROS 2 package.
    -   `pose_detector.py`: Hand pose classification.
    -   `object_detector.py`: Object detection.
    -   `grasp_executor.py`: Robot control logic.
    -   `utils.py`: Robot controller wrapper.
