# arm_v2 print list (Ender 3 V3 SE, 220x220x250)

All files in this folder are already rotated flat-side-down and sit at the bed origin. Qty 1 each unless noted.

| part | X x Y x Z (mm) | contact mm2 | overhang mm2 | note |
|---|---|---|---|---|
| as5600_holder_J1 | 29.7 x 42.5 x 7.4 | 1181 | 138 |  |
| as5600_holder_J2 | 26.2 x 50.0 x 22.4 | 934 | 185 |  |
| as5600_holder_J3 | 50.0 x 26.2 x 13.8 | 934 | 185 |  |
| base_housing | 179.9 x 182.0 x 60.0 | 19457 | 1963 | Large (180x182). Brim optional, 1963 mm2 overhang: check slicer preview. |
| cam_cap | 13.2 x 55.0 x 2.5 | 710 | 0 |  |
| cam_frame | 34.5 x 55.0 x 13.2 | 1664 | 284 |  |
| cam_pan_clamp | 47.5 x 22.0 x 3.0 | 716 | 0 |  |
| cam_tilt_clamp | 22.0 x 46.0 x 3.0 | 683 | 0 |  |
| cam_tilt_yoke | 18.0 x 78.3 x 35.0 | 1352 | 130 |  |
| cheek_A | 100.0 x 27.0 x 108.5 | 2373 | 475 | Prints standing on its 100x27 edge (it has 10-12 mm bosses on both faces, so it cannot lie flat). Use a brim. Bearing seat holes print horizontal. |
| cheek_C | 100.0 x 29.0 x 108.5 | 1913 | 715 | Same as cheek_A: stand on the edge, brim on. |
| elbow_pivot_bracket | 47.0 x 40.0 x 37.5 | 1264 | 442 |  |
| forearm_frame | 60.8 x 54.6 x 37.5 | 3207 | 972 |  |
| forearm_plate_N | 67.6 x 77.5 x 7.0 | 3550 | 0 |  |
| forearm_plate_P | 60.8 x 77.5 x 5.0 | 3285 | 0 |  |
| gripper_body | 44.0 x 60.0 x 26.4 | 2435 | 736 |  |
| gripper_deck | 29.9 x 60.0 x 14.8 | 1471 | 0 |  |
| gripper_lid | 29.9 x 60.0 x 2.7 | 1725 | 0 |  |
| gripper_pinion | 15.7 x 16.0 x 6.4 | 141 | 0 | Has the horn pocket. Cut the MG90S 2-arm horn down to an 8 mm bar (both arms off, screw holes gone), press the hub into the pocket from below, drop of CA glue. Servo M2 screw goes in through the top access hole. |
| idler_roller | 20.0 x 20.0 x 10.0 | 175 | 113 |  |
| idler_spacer_A | 7.0 x 7.0 x 30.8 | 23 | 0 |  |
| idler_spacer_C | 7.0 x 7.0 x 20.2 | 23 | 0 |  |
| intermediate_spacer_A | 13.0 x 13.0 x 31.1 | 76 | 0 |  |
| intermediate_spacer_C | 13.0 x 13.0 x 4.5 | 76 | 0 |  |
| j6_clamp | 47.6 x 14.0 x 3.0 | 340 | 0 |  |
| magnet_cap_J1 | 19.0 x 19.0 x 8.5 | 250 | 33 |  |
| magnet_cap_J2 | 19.0 x 19.0 x 8.5 | 250 | 33 |  |
| magnet_cap_J3 | 12.0 x 12.0 x 5.3 | 80 | 33 |  |
| pulley_80T_compound | 53.4 x 53.4 x 17.2 | 2184 | 377 |  |
| rack_finger_A | 72.0 x 67.0 x 30.0 | 620 | 387 | On its side; ~390 mm2 overhang, supports near teeth not needed if preview is clean. |
| rack_finger_B | 52.8 x 67.0 x 30.0 | 483 | 387 | On its side; same as rack_finger_A. |
| shoulder_spacer_C | 13.0 x 13.0 x 20.5 | 76 | 0 |  |
| tool_flange_arm | 44.0 x 44.0 x 10.0 | 1448 | 75 |  |
| turret_plate | 160.0 x 160.0 x 18.5 | 19911 | 396 |  |
| upper_arm | 177.8 x 177.8 x 39.5 | 6457 | 2914 | 227.6 mm long: place on the bed DIAGONALLY (file is already rotated 45 deg, centre it on the bed). Lies on its side; has an O10 wire bore along its length; has ~2900 mm2 of overhang, so use tree/organic supports touching bed only or check preview. |
| wrist_camera_base | 52.0 x 57.0 x 40.0 | 572 | 933 | Optional (camera wrist). Same orientation logic as wrist_gripper_base. |
| wrist_gripper_base | 52.0 x 84.0 x 40.0 | 572 | 1442 | Stands on its 52x40 end (J5 servo cradle). Needs supports inside the cradle. |
| wrist_pitch_bracket | 50.0 x 40.6 x 57.8 | 1704 | 121 |  |
| yaw_servo_gear | 50.8 x 50.8 x 9.0 | 1613 | 94 |  |

Camera-wrist parts (optional alternative wrist): wrist_camera_base, cam_cap, cam_frame, cam_pan_clamp, cam_tilt_clamp, cam_tilt_yoke.

Checked in Fusion (collision sweep of the assembled model): J2 shoulder -90..+35 deg clear, J3 elbow +-90 deg clear, J4 full roll clear, J5 pitch +-90 deg clear, J6 roll clear.

Magnet caps (J1, J2, J3): pocket O4.1 for the 3.8 x 1.8 mm magnets. Pocket depth sets the sensor gap: J1 1.0 mm deep (magnet sticks out 0.8), J2 2.4 mm, J3 2.1 mm. Target gap magnet-to-chip is about 0.8 mm for all three.
