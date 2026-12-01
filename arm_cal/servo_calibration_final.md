# arm_v2 servo calibration, final values

Calibrated with the standalone sketches in `arm_cal/` (cal2 for the positional servos, cal3 for the base).
Status: **J1, J3, J4, J5, J6 and the gripper are final.** The shoulder J2 (stepper) is NOT finished, see the last section.
Date of the last change: 2026-12-01 (base). The positional servos were finished earlier and are not to be changed.

## How the servos are driven

- PCA9685 at I2C 0x40, 50 Hz, pulse 500 to 2500 µs for 0 to 180 degrees of servo angle.
- Firmware mapping for the positional servos: `servo_deg = 90 + dir * q + zero_offset`, where `q` is the joint angle in degrees.
- Servo angle at joint zero (centre) = `90 + zero_offset`.
- PCA channels are also saved on the ESP32 (Preferences namespace `j1`, keys `ch0` to `ch4` = 14, 13, 12, 11, 10).

## Summary table

| Joint | Servo | PCA ch | dir | zero_offset | min | max | Centre (servo deg) |
|---|---|---|---|---|---|---|---|
| J1 base | continuous 360 servo + AS5600 (mux ch 7) | 15 | -1 | 0 | -68.0 | 108.6 | closed loop, see below |
| J3 elbow | DS3218 | 14 | 1 | -6 | -84 | 96 | 84 |
| J4 forearm roll | positional servo | 13 | 1 | -30 | -60 | 120 | 60 |
| J5 wrist pitch | positional servo | 12 | 1 | 0 | -90 | 90 | 90 |
| J6 wrist roll | positional servo | 11 | 1 | -15 | -75 | 105 | 75 |
| Gripper | positional servo | 10 | 1 | 0 | 24.4 | 100 | percent open, see below |

Positive direction of each joint (as defined in cal2 and cal3):

- J3: forearm tip goes UP (arm unbends upward).
- J4 and J6: clockwise when you look from the arm's base toward the claw.
- J5: claw tip goes UP.
- Gripper: the gripper OPENS.
- J1: dir -1 came from the cal3 `dir` question (counter-clockwise seen from above, answered no). With dir -1 the sensor angle increases clockwise.

## J1 base (continuous servo, closed loop)

- Servo on PCA channel 15, AS5600 sensor on mux 0x73 channel 7.
- Saved on the ESP32 (namespace `j1`): `stopUs` 1530, `minD` 60, `sgn` 1, `zero` set at the straight-ahead pose with `z` in cal3.
- `stop_us: 1530` replaces the older 1548. `min_drive: 60` replaces the older 84.
- Travel limits: min -68.0 and max 108.6 degrees from zero (176.6 degrees in total).
- The magnet is weak (AGC 128 at 3.3 V); it was kept as it is.
- Open item: confirm once that a commanded 20 degrees (`go20` in cal3) is about 20 degrees in reality. An earlier test showed a 4.5 times mismatch.

## Gripper

- Values are in percent open, not degrees. Min 24.4 is closed and max 100 is fully open.
- Servo angles from the firmware mapping `percent = 50 + dir * (servo_deg - 90) / 1.8`: closed is about 43.9 degrees and open is 180 degrees (calculated from the percent values, not measured separately).

## Ready to paste into arm_limits.yaml

```yaml
  J1:
    dir: -1
    zero_offset: 0
    min: -68.0
    max: 108.6
    enabled: true
  j1: {stop_us: 1530, min_drive: 60, sgn: 1}

  J3:
    pca_channel: 14
    dir: 1
    zero_offset: -6.0
    min: -84.0
    max: 96.0
    enabled: true

  J4:
    pca_channel: 13
    dir: 1
    zero_offset: -30.0
    min: -60.0
    max: 120.0
    enabled: true

  J5:
    pca_channel: 12
    dir: 1
    zero_offset: 0.0
    min: -90.0
    max: 90.0
    enabled: true

  J6:
    pca_channel: 11
    dir: 1
    zero_offset: -15.0
    min: -75.0
    max: 105.0
    enabled: true

  GRIPPER:
    pca_channel: 10
    dir: 1
    zero_offset: 0.0
    min: 24.4
    max: 100.0
    enabled: true
```

## Not final yet: J2 shoulder (stepper)

- DRV8825: STEP 25, DIR 26, EN 27. AS5600 on mux channel 2.
- Provisional values: steps per degree 178.47, step direction sign -1. These were measured while the magnet was loose and must be redone.
- Still to do: fix the shoulder sensor wiring (the sensor was not answering on 2026-12-01), then run cal4 (`z`, `sgn`, `stepcal`, `dir`, `lo`, `hi`, `speedtest`, `calc`).
- Until then the shoulder values are not in this file.
