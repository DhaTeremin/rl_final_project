#!/usr/bin/env bash
set -e

# ROS 2 Humble
sudo apt update

# Core MoveIt 2 packages
sudo apt install -y \
  ros-humble-moveit \
  ros-humble-moveit-common \
  ros-humble-moveit-ros-planning \
  ros-humble-moveit-ros-planning-interface \
  ros-humble-moveit-ros-move-group \
  ros-humble-moveit-planners-ompl \
  ros-humble-moveit-ros-visualization \
  ros-humble-moveit-setup-assistant \
  ros-humble-moveit-servo

sudo apt-get install ros-humble-rqt-controller-manager
# Optional but commonly required
sudo apt install -y \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-joint-state-publisher \
  ros-humble-joint-state-publisher-gui \
  ros-humble-xacro

echo "MoveIt 2 installation for ROS 2 Humble completed."
