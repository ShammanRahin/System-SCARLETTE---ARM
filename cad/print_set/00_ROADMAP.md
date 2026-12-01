# arm_v2 roadmap: print, build, assemble (bottom-up in waves)

Rule: print the next wave while you assemble and test the previous one. Never wait for a wave to finish assembling before starting the next print, and never print a wave you have not dry-fitted against its hardware.

## Wave 0 - fit coupons (print first, ~1-2 h total, all small)
Print these together on one plate, they decide whether the rest is safe:
- gripper_pinion  -> trim an MG90S 2-arm horn to an 8 mm bar, press it into the pocket, check it grips and the servo screw reaches through the top hole
- magnet_cap_J3 + magnet_cap_J1 -> your 3.8 x 1.8 mm magnet must drop into the O4.1 pocket with light friction; glue it in (CA or epoxy). Check polarity: all three caps need the same face toward the sensor
- idler_roller -> 624ZZ must press in (seat is 0.3 mm clearance now)
- intermediate_spacer_C -> slide over an M8 rod

If any fails, tell me which and the dimension, and I fix it before the big prints.

## Wave 1 - base and yaw (J1)
Print: base_housing, turret_plate, yaw_servo_gear, as5600_holder_J1, magnet_cap_J1
Hardware: 2x 688ZZ (base), M8x55 bolt + nut, MG996R (yaw) + metal horn, AS5600
Assemble and test: servo turns the turret smoothly, AS5600 reads the magnet. Do this before anything tall goes on top.
Note: base_housing is the longest print (about 180 x 182 mm). Brim off, check preview for the 1963 mm2 overhang.

## Wave 2 - shoulder (J2)
Print: cheek_A, cheek_C (stand on edge, brim on), pulley_80T_compound, idler_roller, idler_spacer_A/C, intermediate_spacer_A/C, shoulder_spacer_C, as5600_holder_J2, magnet_cap_J2
Hardware: M8 shoulder shaft 83 mm, M8 intermediate shaft 83 mm, 4x 688ZZ, M4 idler axle 79 mm, 2x 624ZZ, NEMA17, 2x GT2 20T pulleys, belts 202 and 280
Assemble: cheeks on the turret, bearings in, shafts through spacers, belts, NEMA mounted.
Check before powering: both belts tight with the idler, pulley turns by hand without rubbing.
GT2 20T pulleys: the 5 mm one goes on the NEMA17 shaft. The one on the M8 intermediate shaft needs an 8 mm bore: buy ONE 8 mm bore GT2 20T.
Wiring: cables come up through the O8 hole in turret_plate (x=18.5, y=0 from the base centre), run straight up the free column to the underside of upper_arm, enter the O10 bore and run to the elbow end. Leave a service loop (about 80 mm) in the free column so J1 and J2 can move.

## Wave 3 - upper arm and elbow (J3)
Print: upper_arm (place DIAGONAL on the bed), elbow_pivot_bracket, as5600_holder_J3, magnet_cap_J3
Hardware: DS3218, 624ZZ elbow, M4 elbow pivot bolt, metal horn
Assemble: bracket on the shoulder side, servo in the arm, horn on bracket. Check the arm swings -90 to +35 degrees on J2 and +-90 on J3.

## Wave 4 - forearm and wrist (J4, J5)
Print: forearm_frame, forearm_plate_N, forearm_plate_P, tool_flange_arm, wrist_gripper_base (stands on end, supports), wrist_pitch_bracket
Hardware: MG996R x2 (J4 roll, J5 pitch), metal horns, round horn for J5
Assemble: J4 servo in the frame, flange on its horn, J5 servo into wrist_gripper_base, round horn into wrist_pitch_bracket.

## Wave 5 - gripper and J6
Print: j6_clamp, gripper_body, gripper_deck, gripper_lid, gripper_pinion (already printed in wave 0), rack_finger_A, rack_finger_B
Hardware: MG90S x2 (one drives J6 roll, one the gripper), 2-arm horns (J6 horn used full length, pinion horn trimmed to 8 mm), 2x M3x10 + nuts for the J6 horn, gripper stack uses M3x30 + nuts
Assemble: pinion on the gripper servo first, racks in the deck slots on opposite sides of the pinion, lid on, then J6 servo to the wrist.

## Wave 6 - camera wrist (optional, NOT ready)
wrist_camera_base, cam_cap, cam_frame, cam_pan_clamp, cam_tilt_clamp, cam_tilt_yoke
The yoke sits on the MG90S spline with a plain 5.3 mm hole, the same flaw the pinion had. It needs horn pockets before printing. Do not print this wave yet.

## Final: electronics and first power-up
ESP32, PCA9685, TCA9548A for the AS5600s, stepper driver, 5 V 10 A supply for the servos, 12 V for the stepper. Power the servos one at a time, centre each horn before tightening.
