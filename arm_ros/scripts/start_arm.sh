#!/bin/bash
# Starts the micro-ROS agent, RViz, and the drag-the-claw IK.   ./scripts/start_arm.sh
source /opt/ros/jazzy/setup.bash
source /root/uros_ws/install/local_setup.bash
source /root/arm_ros_ws/install/setup.bash
ros2 launch arm_v2_ros arm_sim.launch.py "$@"
