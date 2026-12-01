# System SCARLETTE: arm_v2

A 6-DOF research arm with a swappable wrist, built around an ESP32 and ROS 2. You drag a claw marker in RViz, or
click a point in space, and the real arm follows. The simulation and the real arm are kept in sync.

- ESP32 (micro-ROS over Wi-Fi) drives a continuous-servo base with an AS5600 encoder, a NEMA 17 shoulder with
  an AS5600 encoder, and positional servos for the elbow, wrist and gripper.
- ROS 2 Jazzy on the PC (WSL): inverse kinematics, RViz, a button page, a calibration and setup page, and a cloud
  of reachable points.
- All 3D-printable parts are in `cad/`.

Start with [docs/ARM_NOTES.md](docs/ARM_NOTES.md) for the hardware, conventions and known issues, and
[arm_ros/README.md](arm_ros/README.md) for how to run it. The plan for reinforcement learning is in
[docs/RL_PLAN.md](docs/RL_PLAN.md).

## Quick start
1. Put your Wi-Fi password in `arm_ros/arm_limits.yaml` (it is `CHANGE_ME` in this repository).
2. Build and flash the firmware: `arm_ros/scripts/gen_config.py`, then PlatformIO in `arm_ros/firmware`,
   then `arm_ros/scripts/flash_usb.ps1 COM5`.
3. Zero the arm standing vertical: serial monitor at 115200, send `z1` then `z2`.
4. In WSL: `cd /root/arm_ros && ./scripts/start_arm.sh`, and open http://localhost:8080/setup.

## Not in this repository
Vendor CAD models of bought parts, compiled firmware images (they contain the Wi-Fi password), and local
build folders.
