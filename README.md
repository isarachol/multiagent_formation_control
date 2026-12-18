# Multi Robot Formation Control
Multi Agent formation control adapted from [this Paper](https://ieeexplore.ieee.org/document/7798527). This is a version adapted from bearing_formation_control (part of ME570 at BU Fall 2024) but adds multi agent capability.

![Diagram](control_simulation_2d/figures/example.png)
Figure 1: 2D simulation: black arrows is desired bearings, yellow lines connect final positions of all the agents

## Tutorials
The tutorials used to create this package are listed below
- https://youtube.com/playlist?list=PLunhqkrRNRhYAffV8JDiFOatQXuU-NnxT&si=Fj2g6RRPw6FBHq-R
- https://docs.ros.org/en/humble/Tutorials/Intermediate/URDF/URDF-Main.html

The following tutorial comes with a directory that includes all the files used for learning how to spawn multiple agents. Very helpful imo.
- https://www.youtube.com/watch?v=76cEpo0pFYU&ab_channel=robotmania

## required installations
-  ros-humble-gazebo-ros-pkgs
-  ros-humble-xacro

## How to use it
mkdir somewhere (ex. ros2_ws). I think the root is usually the place.
mkdir src inside that directory (Now the structure should be like ros2_ws/src)
breaing_formation_control directory should be in the src directory.

build the package in the workspace directory (e.g. ros2_ws)
- colcon build --symlink-install

source it
- source install/setup.bash

run one of these commands
- ros2 launch bearing_formation_control sim_gazebo.launch.py
- ros2 launch bearing_formation_control sim_gazebo.launch.py world:=./src/bearing_formation_control/worlds/random.world

This launch file should launch gazebo and rviz to visualize.

To drive it around using teleop key, run this command. (Note that the topic is not /cmd_vel)
- ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r /cmd_vel:=diff_cont/cmd_vel_unstamped
