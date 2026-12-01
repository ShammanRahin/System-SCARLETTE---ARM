#!/bin/bash
# sync edited sources from Windows into WSL copy, then build firmware + colcon package
S=/mnt/c/Users/Rahin/Documents/arm_v2_parts/arm_ros
cp $S/arm_limits.yaml /root/arm_ros/arm_limits.yaml
cp $S/firmware/include/arm_config.h /root/arm_ros/firmware/include/arm_config.h
cp $S/arm_v2_ros/config/arm.rviz /root/arm_ros/arm_v2_ros/config/arm.rviz
cp $S/firmware/src/main.cpp /root/arm_ros/firmware/src/main.cpp
cp $S/arm_v2_ros/arm_v2_ros/claw_ik.py /root/arm_ros/arm_v2_ros/arm_v2_ros/claw_ik.py
cd /root/arm_ros/firmware
env -u ROS_DISTRO -u AMENT_PREFIX_PATH /root/.platformio/penv/bin/pio run 2>&1 | tail -15
ls -l .pio/build/*/firmware.bin
md5sum .pio/build/*/firmware.bin
echo BUILD_DONE
