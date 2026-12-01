# arm_v2: everything about the arm (as of 2 Dec 2026)

## Hardware
| Part | Detail |
|---|---|
| Controller | ESP32 DOIT DEVKIT V1, firmware in `arm_ros/firmware` (PlatformIO, micro-ROS over Wi-Fi) |
| Servo driver | PCA9685 at I2C 0x40, 50 Hz, 500-2500 us for 0-180 degrees |
| I2C mux | PCA9548A at 0x73; AS5600 magnetic encoders (all at 0x36) on channel 7 (J1) and channel 2 (J2) |
| J1 base | continuous 360 degree servo on PCA channel 15, closed loop with the AS5600 |
| J2 shoulder | NEMA 17 + DRV8825 (STEP 25, DIR 26, EN 27), closed loop with the AS5600 |
| J3 elbow | DS3218 20 kg servo, PCA channel 14 |
| J4, J5, J6 | positional servos on PCA channels 13, 12, 11 |
| Gripper | positional servo, PCA channel 10, value in percent open |
| Power | 5 V 10 A supply for the servos, separate supply for the stepper, common ground |

Link lengths used by the kinematics: shoulder 150 mm above the base origin, upper arm 170 mm, forearm to wrist
centre 150 mm, wrist centre to fingertip 130 mm.

Parts bought from RoboticsBD and BDTronics. Vendor CAD models (Nema 17, DS3218, AS5600, servo horns, ESP32-CAM,
GT2 pulley, MG90S, MG996R) are **not** in this repository.

## Joint conventions
- Angles in degrees in the **simulation frame**. Sim zero is the arm straight out and level; **home is vertical**:
  J2 = +90, J1 = 0, and J3-J6 as saved by the HOME button (`arm_home.json`).
- J2, J3 and J5 turn about -Y (positive tips the arm up); J1 about +Z; J4 and J6 about +X.
- Servo joints: `servo_deg = 90 + dir * q + zero_offset`. Gripper: `percent = 50 + dir * (servo - 90) / 1.8`.
- J1 and J2 report the sensor angle: `sensor = dir * q + zero_offset`.
- `arm_ros/arm_limits.yaml` holds min, max, speed, direction and offset for every joint. It is read by the PC
  (`kin.py`, `claw_ik.py`) and turned into the firmware header by `scripts/gen_config.py`.
- Wi-Fi password in the yaml and in the Arduino sketch is a placeholder, `CHANGE_ME`. Put your own in before building.

## Software
```
RViz (blue = simulation, orange ghost = real arm)
  drag the green arrow, or pick a point with the Publish Point tool
        -> claw_ik.py (IK, limits, rate limit) -> /arm/joint_cmd
                                                    | Wi-Fi, micro-ROS agent, UDP 8888
ESP32 firmware <--------------------------------------+
  publishes /arm/joint_state -> real_bridge.py -> orange ghost
```
- `claw_ik.py` also serves web pages on `http://localhost:8080`: `/` (HOME, open/half/close gripper),
  `/cal` (direction test), `/setup` (jog to any angle, Set MIN / Set MAX / Set HOME).
- Reachable-points cloud: published on `/reach_cloud`; clicks that cannot be solved exactly snap to the nearest
  reachable point.
- Windows 11 build 21996 has no WSL mirrored networking, so WSL stays on NAT. `scripts/udp_relay.py` forwards
  LAN UDP 8888 to the agent inside WSL. Do not run `apply_limits.sh` on that setup: it rewrites the agent IP to
  the WSL NAT address.

## Firmware behaviour worth knowing
- **Shoulder is energised from the first instant of boot**, so a reset does not drop the arm.
- `z1` / `z2` over serial (115200, newline) set the current J1 / J2 pose as zero. After either, that joint
  ignores ROS commands until ROS sends a value within 3 degrees of the joint's real angle.
- **Home**: the HOME pose of J3-J6 and the gripper is stored on the ESP32 (flash) when you press SET HOME HERE,
  and the servos take that pose at power-on.
- **Limits** pressed on the setup page are stored on the ESP32 as well; `claw_ik` re-sends the yaml limits each
  time it connects, so the yaml stays the master copy. Serial command `lc` clears the stored limits.
- Other serial commands: `h` hold shoulder, `e` release shoulder, `p` print state, `m<n>` select the J2 mux channel.
- If Wi-Fi or the agent drops, every joint holds its last position.

## Current limits (sim degrees)
J1 -68.0 .. 108.6, J2 0.0 .. 149.6, J3 -35.0 .. 84.0, J4 -60.0 .. 120.0, J5 -90 .. 90 (direction flipped), J6 -75 .. 105, gripper 24.4 .. 100 percent. Check
`arm_limits.yaml` for the live values.

## Reach
Checked on 2 Dec 2026 with J4 limited to 45 .. 120 degrees: the claw tip could touch the floor (z = 0 at the base)
only between about 0.25 m and 0.40 m from the base, because J2's 0 degree minimum stops the shoulder leaning
further forward than horizontal, and the narrow J4 range removed most reachable claw orientations (freeing J4
alone made 5 of 15 test points reachable; freeing J3 made all 15 reachable). J4 was then widened to
-60 .. 120; the reach has not been re-checked on the real arm. Run `arm_ros/scripts/reach_check.py`,
`click_test.py` and `blocker_test.py` after changing limits.

## Known issues and open items
- ESP32 brownouts when J1 moves (power or grounding; add a bulk capacitor and check the ground).
- J1: confirm a commanded 20 degrees is about 20 degrees (an earlier test showed a mismatch).
- J2 steps per degree and direction were measured with a loose magnet and should be re-measured.
- J3-J6 have no position feedback; their reported angle is the commanded angle.
- Power box and stepper supply box are not designed yet.
- The wiring plan in `cad/print_set/00_WIRING.md` is the original plan; current PCA channels are those in
  `arm_limits.yaml` (J1 15, J3 14, J4 13, J5 12, J6 11, gripper 10).

## Where things are
| Folder | Contents |
|---|---|
| `arm_ros/` | ROS 2 package, firmware, `arm_limits.yaml`, scripts |
| `arm_cal/` | stand-alone calibration sketches (cal0..cal5) and `servo_calibration_final.md` |
| `legacy_arduino/` | first Wi-Fi web controller and small test sketches |
| `cad/print_set/` | numbered STL files to print, print list, status, roadmap, wiring plan |
| `cad/raw_stl/` | raw STL exports of the same parts |
| `cad/electronics_box/` | PCB box and cable guide parts |
| `cad/fit_tests/` | fit-test pieces (0.5 mm clearance; 0.3 mm for small bearing seats) |
| `docs/` | these notes and the reinforcement learning plan |
