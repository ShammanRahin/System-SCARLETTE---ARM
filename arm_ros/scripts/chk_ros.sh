#!/bin/bash
date
ps -eo pid,lstart,args | grep -E 'claw_ik|real_bridge' | grep -v grep | cut -c1-140
stat -c '%y %n' /root/arm_ros/arm_v2_ros/arm_v2_ros/claw_ik.py
ls /root/arm_ros_ws/install/arm_v2_ros/lib/python3*/site-packages/arm_v2_ros/claw_ik.py 2>/dev/null | xargs -r stat -c '%y %n'
