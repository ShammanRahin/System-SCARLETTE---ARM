# arm_v2 wiring plan

## Cable path (measured in the model)
base interior -> O8 hole in turret_plate (x=18.5, y=0 from base centre) -> straight up the free column -> O10 entry hole on the underside of upper_arm -> O10 bore along the arm (about 112 mm) -> open elbow fork -> zip-tied loop across the elbow -> along forearm_frame (open frame) -> through the open window in tool_flange_arm -> wrist_gripper_base (open frame) -> across J5 -> J6 servo and gripper servo.
The wrist parts and forearm are open frames, so cables are tied to the rails with ordinary zip ties. No extra holes are needed there.
Leave service loops: about 80 mm in the column under the arm (J1 and J2), about 60 mm across the elbow (J3), about 80 mm across J5. Never run cables tight across a joint.

## What goes through the arm bore (about 19 thin wires)
- DS3218 (J3): 3 wires
- MG996R J4: 3 wires
- MG996R J5: 3 wires
- MG90S J6: 3 wires
- MG90S gripper: 3 wires
- AS5600 at J3: 4 wires (3V3, GND, SDA, SCL)
Use 24-26 AWG silicone wire or servo extension leads. The O10 bore stays under half full.

## Approximate lengths from the turret hole (plan extension leads)
- J3 DS3218: about 400 mm
- J4: about 500 mm
- J5: about 600 mm
- J6: about 650 mm
- gripper: about 700 mm
Stock servo leads are usually 250-300 mm (MG996R, MG90S), so J4, J5, J6 and the gripper need extension leads of about 300-450 mm. Check your actual lead lengths.

## Controller side
- PCA9685 channels: 0 J1, 1 J3, 2 J4, 3 J5, 4 J6, 5 gripper
- TCA9548A (AS5600 all share address 0x36): channel 0 AS5600 J1, 1 AS5600 J2, 2 AS5600 J3
- TMC stepper driver -> NEMA17 (J2) on 12 V; ESP32 STEP/DIR/EN pins
- 5 V 10 A supply for all servos; common ground with ESP32 and stepper supply
- 1000-2200 uF capacitor across the servo power input at the PCA9685
- J3 AS5600 is on a long cable: twisted SDA/GND and SCL/3V3 pairs, 4.7k pull-ups, I2C at 100 kHz

## J2 (NEMA17) limits, no limit switch needed
The AS5600 on the shoulder shaft gives an absolute angle at power-up, so no homing run. Set software limits: -90 to +35 degrees (the arm hits the base past about 40 degrees down). Also keep the tool above the table: with the arm straight the tip reaches the base level at about 20 degrees down.
