# arm_v2: drag the claw in RViz, the real arm follows

```
RViz (blue = simulation, orange ghost = real arm)
   drag the green arrow  ->  claw_ik (inverse kinematics)  ->  /arm/joint_cmd
                                                                  |  Wi-Fi, micro-ROS (UDP 8888)
ESP32 firmware  <-------------------------------------------------+
   J1 closed loop (AS5600 mux 7) | J2 closed loop (AS5600) | J3..J6, gripper servos
   publishes /arm/joint_state  ->  real_bridge  ->  orange ghost in RViz
```

Everything lives in `Documents\arm_v2_parts\arm_ros\` on Windows and in `/root/arm_ros` inside WSL
(distro `LFR-Ubuntu`). The ROS workspace is `/root/arm_ros_ws`.

## 1. One-time setup

1. **Network (administrator PowerShell, once):**
   `powershell -ExecutionPolicy Bypass -File Documents\arm_v2_parts\arm_ros\scripts\setup_network_admin.ps1`
   It turns on WSL "mirrored" networking and opens UDP 8888, so the ESP32 can reach the agent. It restarts WSL.
2. **Flash the ESP32 once by USB** (`COM5`), from Windows PowerShell:
   `cd Documents\arm_v2_parts\arm_ros\scripts ; .\flash_usb.ps1 COM5`
   After that, updates go over Wi-Fi (`apply_limits.sh`).
3. **Set the zero pose**: put the arm straight out and level (J1 pointing forward), open the Arduino
   Serial Monitor at 115200 (or any serial tool on COM5), type `z1`, then `z2`. These store "straight out"
   as 0° for the base and the shoulder.

## 2. Every day

In WSL (`wsl -d LFR-Ubuntu`):
```
cd /root/arm_ros && ./scripts/start_arm.sh
```
RViz opens. The micro-ROS agent runs in the same terminal. When the ESP32 connects, the simulation
snaps to the real arm's pose. Drag the green arrow (arrows = move, rings = rotate). Right-click it for:
Follow real arm on/off, Freeze, Gripper open/half/close, Home pose, Marker to arm.

`./scripts/start_arm.sh agent:=false` starts RViz and IK without the agent (simulation only).

## 3. Setting min / max angles, speeds and directions

Edit **one file**: `arm_limits.yaml` (in `Documents\arm_v2_parts\arm_ros\` and `/root/arm_ros/`).
For each joint:

| key | meaning |
|---|---|
| `min`, `max` | allowed range in degrees (0 = arm straight out) |
| `max_speed` | degrees per second |
| `dir` | `1` or `-1`: flip it if the real joint moves opposite to the simulation |
| `zero_offset` | trim in degrees if a servo joint isn't at 0 when the servo is at 90° |
| `enabled` | `false` = the ESP32 ignores that joint (use while a servo isn't working) |
| `pca_channel` | PCA9685 channel of a servo joint |

Then run `./scripts/apply_limits.sh` in WSL. It regenerates the firmware header, fills in this PC's IP as
the agent address, rebuilds the firmware and sends it to the ESP32 over Wi-Fi. The simulation reads
the same file at start-up, so restart `start_arm.sh` too.

Both sides enforce the limits: the PC never asks for a pose outside them, and the ESP32 clamps every
command again, so a stray command still can't push a joint past its limit.

### First-time joint check (do this before trusting live follow)
1. Start with `Follow real arm` OFF in the marker menu.
2. Turn follow ON and move the arrow slightly, one joint's worth at a time. If a real joint turns the wrong way
   compared with the blue model, flip its `dir`, run `apply_limits.sh`, restart.
3. Tighten `min`/`max` to what the printed arm can actually do without hitting itself.
4. Joints J5, J6 and the gripper start `enabled: false` because their servos did not move earlier. Find their
   real PCA channels with `servo_ch_test`, put them in the yaml, set `enabled: true`.

## 4. Safety built in
- Commands are rate-limited to `max_speed`; the ESP32 ramps servos at the same speed.
- J1 and J2 stop and flag a fault (shown as an orange warning in the terminal) if they don't converge.
- If the Wi-Fi or the agent drops, every joint holds its last position.
- The shoulder motor stays energized (holding) while the ESP32 is on.

## 5. Notes
- Mesh visuals are simplified: each of the 6 Fusion assemblies is attached to one link, so some small parts
  (for example the J5 bracket) don't pivot visually. The kinematics use the real measured joint positions:
  shoulder 150 mm above the base origin, upper arm 170 mm, forearm to wrist centre 150 mm, wrist centre to
  fingertip 130 mm.
- The IK solves position and orientation for all 6 joints (wrist J4/J5/J6 meet at one point). If a pose is
  outside the limits, the model shows the closest pose it can reach.
