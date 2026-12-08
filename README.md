<h1 align="center">6-DoF Robotic Arm</h1>

<p align="center">
  A robotic manipulation platform for motion planning, analytical inverse
  kinematics, trajectory control, and perception-aware planning using
  ROS, MoveIt, and Gazebo.
</p>

<p align="center">
  <img alt="C++" src="https://img.shields.io/badge/C%2B%2B-11-00599C?logo=cplusplus&amp;logoColor=white">
  <img alt="ROS" src="https://img.shields.io/badge/ROS-Noetic-22314E?logo=ros&amp;logoColor=white">
  <img alt="MoveIt" src="https://img.shields.io/badge/Planning-MoveIt-467B66">
  <img alt="Gazebo" src="https://img.shields.io/badge/Simulation-Gazebo%2011-E57823">
  <img alt="IKFast" src="https://img.shields.io/badge/Kinematics-IKFast-6750A4">
  <img alt="PCL" src="https://img.shields.io/badge/Perception-PCL-007ACC">
</p>

<p align="center">
  <a href="#demo">Demo</a> ·
  <a href="#features">Features</a> ·
  <a href="#architecture">Architecture</a> ·
  <a href="#installation">Installation</a>
</p>

## Demo

<table>
  <tr>
    <td align="center"><b>Filtered Point Cloud</b></td>
    <td align="center"><b>OctoMap Generation</b></td>
    <td align="center"><b>Selective Collision Configuration</b></td>
  </tr>
  <tr>
    <td>
      <img src="https://drive.google.com/uc?export=view&id=1ibvJi3YhnAwvcO17GX6TZhM4_OUAAdyE"
           alt="Filtered point cloud data"
           width="350">
    </td>
    <td>
      <img src="https://drive.google.com/uc?export=view&id=1aIRiaYav0WUM5_HFjkn2oanGViiooOTX"
           alt="OctoMap generated from processed point cloud data"
           width="350">
    </td>
    <td>
      <img src="https://drive.google.com/uc?export=view&id=1YU-VBAozAQOEHTdl8ZJHobHELmK8KhzD"
           alt="Selective collision configuration in MoveIt"
           width="350">
    </td>
  </tr>
</table>

## Overview

A modular robotic manipulation platform developed around a
six-degree-of-freedom serial manipulator with a Robotiq 2F-140
gripper.

The platform integrates URDF/Xacro-based robot modelling,
Gazebo physics simulation, ROS-based trajectory controllers,
and MoveIt for motion planning and execution.

An analytical inverse kinematics solver generated using IKFast
is integrated as a MoveIt kinematics plugin. The platform also
supports perception-based planning through point cloud
preprocessing and OctoMap-based occupancy representation.

## Features

| Module | Capabilities |
|---|---|
| Robot modelling | 6-DoF manipulator, URDF/Xacro, visual and collision meshes |
| End-effector | Robotiq 2F-140 gripper and force/torque sensor model |
| Inverse kinematics | Analytical IKFast solver integrated with MoveIt |
| Motion planning | Joint-space and Cartesian-space planning through MoveIt |
| Trajectory control | ROS joint trajectory controllers and action interfaces |
| Physics simulation | Gazebo environments and simulated robot dynamics |
| 3D perception | Point cloud preprocessing using PCL |
| Occupancy mapping | OctoMap generation from processed point cloud data |
| Collision management | Planning scene objects and Allowed Collision Matrix configuration |
| Manipulation | Experimental pick-and-place and gripper control routines |
| Visualization | Robot state, planning scene, and trajectory visualization in RViz |

## Robot Configuration

| Component | Description |
|---|---|
| Robot type | Serial robotic manipulator |
| Degrees of freedom | 6 revolute arm joints |
| Joint configuration | Base, Shoulder, Elbow, Wrist 1, Wrist 2, Wrist 3 |
| Gripper | Robotiq 2F-140 |
| Kinematics solver | IKFast |
| Actuation interface | ROS PositionJointInterface |
| Arm controller | JointTrajectoryController |
| Perception sensor | Simulated Kinect RGB-D camera |
| Occupancy representation | OctoMap |

## Architecture

```mermaid
flowchart TD
    A[Robot Description - URDF / Xacro] --> B[Gazebo Simulation]
    A --> C[MoveIt Robot Model]

    B --> D[ROS Controllers]
    D --> E[Robot State Feedback]

    E --> C

    B --> F[RGB-D Camera]
    F --> G[Point Cloud Preprocessing - PCL]
    G --> H[OctoMap]

    H --> I[MoveIt Planning Scene]
    C --> I

    J[Motion Planning Request] --> K[MoveIt Motion Planner]
    L[IKFast Solver] --> K
    I --> K

    K --> M[Joint Trajectory]
    M --> D

    I --> N[RViz Visualization]
    E --> N
```

## Motion Planning and Control

The motion planning and execution pipeline integrates:

- Robot state and joint limit information.
- Analytical inverse kinematics using IKFast.
- MoveIt motion planning with OMPL as the default pipeline.
- Planning scene and collision information.
- Joint trajectory generation and execution.
- ROS trajectory controllers for the arm and gripper.

The repository also contains experimental C++ implementations
for arm motion, joint trajectory control, planning scene
management, and pick-and-place operations.

## Perception-Aware Motion Planning

The perception pipeline integrates with the companion
[Robot Vision](https://github.com/anubhav1772/robot_vision)
package.

```mermaid
flowchart LR
    A[RGB-D Camera] --> B[Raw Point Cloud]
    B --> C[PCL Preprocessing]
    C --> D[Filtered Point Cloud]
    D --> E[OctoMap]
    E --> F[MoveIt Planning Scene]
    F --> G[Collision-Aware Planning]
```

Processed point cloud data is provided to the MoveIt occupancy
map monitor for OctoMap generation.

The planning scene implementation also demonstrates collision
object management and selective modification of the Allowed
Collision Matrix for manipulation tasks.

## Installation

### Requirements

- Ubuntu 20.04
- ROS Noetic
- Gazebo 11.11.0
- MoveIt
- ros_control
- PCL 1.13.1 (originally documented version)
- OctoMap
- Robot Vision package

For the original PCL installation procedure, refer to the
[PCL documentation](https://pcl.readthedocs.io/projects/tutorials/en/latest/compiling_pcl_posix.html).

### Install Dependencies

```bash
sudo apt update

sudo apt install ros-noetic-moveit \
    ros-noetic-moveit-visual-tools \
    ros-noetic-gazebo-ros-pkgs \
    ros-noetic-gazebo-ros-control \
    ros-noetic-ros-control \
    ros-noetic-ros-controllers \
    ros-noetic-xacro \
    ros-noetic-octomap \
    ros-noetic-pcl-ros \
    ros-noetic-trac-ik-lib \
    liblapack-dev
```

### Clone and Build

```bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src

git clone https://github.com/anubhav1772/6-dof-robotic-arm.git
git clone https://github.com/anubhav1772/robot_vision.git

cd ~/catkin_ws

source /opt/ros/noetic/setup.bash

rosdep install --from-paths src --ignore-src -r -y

catkin_make
source devel/setup.bash
```

Install the additional PCL dependencies documented in the
Robot Vision repository before building.

### Launch Simulation

**Terminal 1 — Gazebo**

```bash
source ~/catkin_ws/devel/setup.bash

roslaunch owr_gazebo owr_spawn.launch gui:=true
```

**Terminal 2 — MoveIt and RViz**

```bash
source ~/catkin_ws/devel/setup.bash

roslaunch owr_moveit_config owr_simulation_execution.launch
```

The second launch file also starts the point cloud
preprocessing node from the Robot Vision package.

### Launch the Trajectory Planning GUI (Optional)

For interactive waypoint programming, manual jogging,
joint-space control, and Cartesian trajectory planning,
install the companion
[Trajectory Planning GUI](https://github.com/anubhav1772/trajectory_planning_gui).

```bash
cd ~/catkin_ws/src

git clone https://github.com/anubhav1772/trajectory_planning_gui.git

cd ~/catkin_ws

catkin_make
source devel/setup.bash

roslaunch trajectory_planning_gui trajectory_planning_gui.launch
```

## Repository Structure

```text
6-dof-robotic-arm/
├── images/                                  # Demonstration images
├── owr_description/                         # Robot description
│   ├── meshes/                              # Visual and collision meshes
│   ├── objects/                             # Environment objects
│   └── urdf/                                # URDF and Xacro models
├── owr_gazebo/                              # Physics simulation
│   ├── config/                              # Controller configuration
│   ├── launch/                              # Simulation launch files
│   ├── models/                              # Gazebo models
│   └── worlds/                              # Simulation environments
├── owr_gripper_ikfast_arm_manipulator_plugin/ # Analytical IK solver
├── owr_manipulation/                        # Manipulation examples
│   └── src/                                 # Planning and control routines
└── owr_moveit_config/                       # MoveIt configuration
    ├── config/                              # Planning and kinematics settings
    ├── launch/                              # MoveIt launch files
    └── src/                                 # Kinematics tests and utilities
```

## Related Projects

| Project | Description |
|---|---|
| [Trajectory Planning GUI](https://github.com/anubhav1772/trajectory_planning_gui) | C++/Qt interface for interactive motion planning, waypoint programming, and robot control |
| [Robot Vision](https://github.com/anubhav1772/robot_vision) | PCL-based point cloud preprocessing, segmentation, and object clustering |

## Scope and Compatibility

The platform targets ROS Noetic and Gazebo Classic on
Ubuntu 20.04. ROS 2 compatibility has not been established.

The documented workflow is simulation-based. Hardware
deployment requires additional controller integration,
safety checks, and validation.
