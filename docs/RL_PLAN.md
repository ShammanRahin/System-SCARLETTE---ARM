# Reinforcement learning (sim-to-real) plan for arm_v2

Goal: let the arm learn skills in simulation, then run them on the real arm. This plan is built around what the
arm actually is today, including its weak points.

## 0. Be clear about what RL is for here

- **Plain reaching is already solved.** `claw_ik.py` does analytic inverse kinematics, and click-to-go uses it.
  An RL reaching policy will not beat it. Train reaching only as the first exercise to check the whole pipeline.
- **RL earns its place** where IK cannot help: grasping and pushing objects, contact with the floor or a table,
  tolerating a loose or badly calibrated servo, and behaviours that react to a camera.
- Because J3-J6 are hobby servos with no feedback, **the sim-to-real gap will be large**. The plan spends effort
  on measuring the real arm first, not on training.

## 1. What the real arm gives a policy to work with

| Joint | Actuator | Feedback | Notes |
|---|---|---|---|
| J1 base | continuous 360 servo | AS5600 (closed loop) | slow, dead zone, deadband about 1 degree |
| J2 shoulder | NEMA 17 + DRV8825 | AS5600 (closed loop) | slow (10 deg/s limit), holds with current |
| J3 elbow | DS3218 20 kg servo | none | AS5600 holder is printed but not fitted |
| J4, J5, J6, gripper | hobby servos | none | the reported angle is the commanded angle, not the measured one |

- Commands go over Wi-Fi (micro-ROS, UDP) at 20 Hz, rate-limited per joint.
- **Latency and jitter** are therefore tens of milliseconds, with occasional drops.
- Known hardware issue to fix before any autonomous policy: the ESP32 can brown out and reset when J1 moves.

## 2. Phases

### Phase 1: measure the real arm (system identification)
1. Fit an AS5600 to J3 (the holder `as5600_holder_J3` is already in `cad/print_set/`) so at least the elbow
   reports its true angle.
2. Record step responses of each joint from the ESP32 state topic: delay, maximum speed, overshoot, deadband,
   backlash, and sag under load.
3. Measure link masses (kitchen scale) and compare with the CAD estimate. Note the servo stall torques from the
   datasheets (DS3218: about 20 kg.cm).
4. Save the numbers in a new file `rl/real_arm_params.yaml`.

### Phase 2: digital twin
- Simulator: **MuJoCo** (runs on a normal PC or in WSL, no special GPU needed). **Isaac Lab** is the heavier
  option and needs a recent NVIDIA RTX card; use it only if the PC has one.
- Generate the model from `arm_limits.yaml` and the link lengths in `kin.py` (shoulder 150 mm above the base,
  upper arm 170 mm, forearm 150 mm, wrist centre to tip 130 mm). One script, `rl/make_mjcf.py`, so the yaml stays
  the single source of truth for limits, directions and offsets.
- Model each servo, not as an ideal joint: a rate limit (`max_speed`), a first-order lag, a deadband, backlash,
  a torque limit, and the command delay. The stepper joint is a velocity-limited position joint.
- **Check the twin before training**: replay the Phase 1 step tests in simulation and compare. Tune until the
  curves match.

### Phase 3: first task, reach a point on the floor or in the air
- Observation: joint angles (6), joint velocities (6), target xyz (3), previous action (6).
- Action: change in each joint target per step, scaled and clipped to `max_speed * dt`. This keeps the policy
  inside the same rate limiter the real arm uses.
- Reward: negative distance to the target, a bonus inside 1 cm, a penalty for jerky actions, a penalty near joint
  limits, and a large penalty for hitting the floor or the base.
- Algorithm: PPO (Stable-Baselines3 or rsl_rl). Many environments in parallel (MJX on a GPU, or 16 to 32 CPU
  environments).
- Success measure: compare against the IK controller on the same random targets (final error, time, smoothness).

### Phase 4: domain randomization
Randomize what is actually uncertain on this arm, not generic values:
- **Zero-offset error of +/- 3 degrees per joint** (the calibration error you fight by hand today).
- Servo speed +/- 20%, command latency 20 to 100 ms with random drops, deadband and backlash 0 to 2 degrees.
- Link masses +/- 10%, servo sag under load, floor height +/- 1 cm, observation noise on J1 and J2.
- Target position noise, and (for vision) lighting, colour and camera pose.

### Phase 5: deploy safely
1. A ROS node runs the policy on the PC and publishes through the existing path (`/arm/joint_cmd`). Both the PC
   and the ESP32 keep their min/max clamps, so a bad action cannot push a joint past its limit.
2. **Shadow mode first**: run the policy against the real arm's reported state without sending commands, and
   compare its output with IK.
3. First live runs: speed scaled down to 25%, targets well above the floor, one hand on the power switch, the
   Freeze option ready.
4. Raise speed and lower the targets only after the real error matches the simulation. Feed any mismatch back to
   Phase 1 and Phase 2.
5. Add an action-smoothing filter and a jerk penalty so the policy does not chatter the servos.

### Phase 6: grasping with the wrist camera
- Do not train end to end from pixels first. Detect the object with a marker (ArUco) or colour in the camera image,
  turn it into an xyz target, and feed that to the policy. This keeps the policy small and training fast.
- If a camera policy is wanted later, train a state-based teacher in simulation and distil it into a vision policy
  (teacher-student) with strong image randomization.

## 3. Alternative or complement: learning from demonstration
Your research list already includes it. Move the arm by hand or with the RViz marker, record trajectories, and
train a behaviour-cloning policy. It needs no simulator and has no sim-to-real gap, and it can later seed RL.

## 4. Proposed layout in this repo
```
rl/
  real_arm_params.yaml   measured delays, speeds, backlash, masses
  make_mjcf.py           arm_limits.yaml + kin.py -> MuJoCo model
  envs/reach.py          Gymnasium environment (task 1)
  train_ppo.py
  eval_vs_ik.py
  ros_policy_node.py     runs the policy on the real arm (shadow mode first)
```

## 5. Open questions (answers change the plan)
- Which GPU does the PC have? That decides MuJoCo CPU, MJX, or Isaac Lab.
- Is the first goal reaching, picking a specific item, or the "alive" behaviours (waving, following a person)?
- Will an AS5600 be fitted on J3, and when? It makes a large difference to how well simulation can match reality.
