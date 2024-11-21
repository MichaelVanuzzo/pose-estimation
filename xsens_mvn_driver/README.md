# Xsens MVN Driver

## Requirements

This version was tested under Ubuntu 22.04 and requires 
- ROS2 Humble <https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html>
- XSens MT Software Beta for Linux <https://www.xsens.com/software-downloads>

## Compile and Run under Ubuntu
```
source /opt/ros/humble/setup.bash
cd <workspace_folder>
colcon build --symlink-install
source <workspace_folder>/install/setup.bash
ros2 launch xsens_mvn_driver xsens_mvn_driver_launch.py
```
