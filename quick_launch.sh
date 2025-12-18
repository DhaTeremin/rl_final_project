#!/usr/bin/env bash

set -e

clear
colcon build
source install/setup.bash
ros2 launch simulation_launch simulation.launch.py
