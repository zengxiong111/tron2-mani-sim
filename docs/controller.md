# Controller architecture and validation

**English** · [简体中文](controller.zh-CN.md) · [Project home](../README.md)

## Supported scope

| Component | Support |
| --- | --- |
| Controller | Official V2.8.7 ARM64 dual-arm plugin |
| Simulator | MuJoCo and Isaac Sim with CPU PhysX ([tested versions](../validation/upstream.json)) |
| Joint order | Left arm 7, right arm 7, head pitch, head yaw |
| Commands | MoveJ, MoveP, MoveL (including multi-waypoint blending), ServoJ, ServoP |
| Arm groups | 0 = left, 1 = right, 2 = dual |
| State | Joint position, velocity, acceleration, effort; controller FK position and orientation |
| Tests | Live Move/Servo suite, 8 N·m simulated elbow perturbation, repeated goals |

The software targets isolated simulation only. The guest has no host drive, robot device, or bridged network. Both forwarded ports bind to host loopback. Run guest scripts only through the supplied launcher.

## How the controller works

Suppose a benchmark wants the left end effector to travel 2 cm along the base X axis. It reads the current pose, adds `0.02` to the left arm's `x`, and calls `move_l`. **The official Arm plugin plans the trajectory and issues joint commands. The adapter computes motor torques, and the physics engine determines the resulting motion.** The plugin uses the resulting joint feedback for subsequent updates.

```mermaid
flowchart TB
    B["Benchmark policy"] <-->|"Goals and observations"| C["ControllerClient"]
    P["MuJoCo or Isaac Sim"] <-->|"State and torque"| L["MotorBridge and sim loop"]
    C <-->|"TCP 28479 · JSON"| S
    L <-->|"TCP 28477 · binary frames"| G
    subgraph VM["Isolated ARM64 QEMU guest"]
        S["Control server"] <-->|"Move, Servo and EE pose"| A["V2.8.7 Arm plugin"]
        G["Motor gateway"] <-->|"Joint state and commands"| A
    end
```

### From boot to the first goal

1. **Prepare the controller and model.** [prepare.py](../runtime/prepare.py) verifies the archive and selected files, builds a boot image with the ARM64 controller and its dependencies, and extracts the DACH_TRON2A model for the host. Inside the guest, [the MROS configuration](../runtime/mini.yaml) loads only the dual-arm plugin.
2. **Start the motor stream first.** The [launcher's](../runtime/run_vm.sh) `Ready. Start the simulation client` message means the gateway is listening. The simulator sends the initial pose repeatedly on port 28477 and starts advancing physics when the first motor command arrives. [The guest](../runtime/trial.sh) activates the plugin after at least 30 state frames and successful MROS negotiation. It marks the controller ready after more than 15 motor commands. Use `wait_ready(servo=True)` to also check the Servo publisher.
3. **Submit actions on a separate connection.** [The control server](../runtime/control_server.py) accepts newline-delimited JSON on port 28479. It checks arm groups, array sizes and quaternion norms, and enforces URDF limits on joint targets. Keep the motor stream running during planning and while waiting for replies. Run `python -m tron2_sim --backend mujoco --serve` separately, or follow [the motion suite](../examples/motion_suite.py) and issue requests in a worker thread while the main thread calls `SimulationLoop.tick()`.

| Benchmark action | Route inside the guest | What a successful reply means |
| --- | --- | --- |
| MoveJ for joint angles, MoveP for a Cartesian endpoint, MoveL for a straight path with optional blended waypoints | The plugin plans and executes a trajectory requested through `/arm/move/cmd`. | The controller accepted the request. Check feedback for completion. |
| ServoJ for joint targets, ServoP for Cartesian targets | The gateway publishes successive targets to `/arm/servo/cmd`. The plugin handles tracking and priority. | The gateway published one sample. Check feedback for tracking. |

Move takes priority over Servo. Wait for the previous Move to finish before streaming. The [motion API](benchmark.md#motion-interfaces) describes arm selection, target units and pose conventions.

### One pass through the motor loop

1. [MotorBridge](../tron2_sim/client.py) sends a binary `STS1` frame with position (rad), velocity (rad/s), acceleration (rad/s²) and effort (N·m) for each channel. [NAMES](../tron2_sim/protocol.py) fixes the order to seven left arm joints, seven right arm joints, head pitch and head yaw.
2. [The gateway](../runtime/gateway.py) publishes the state on `/hil287/state` and immediately returns a `CMD2` frame with the latest `/hil287/cmd` and both end-effector positions. The plugin runs asynchronously, so consecutive replies can carry the same command. Each command contains desired angles `q_ref`, desired velocities `dq_ref`, feedforward torques `tau_ff` and gains `kp` and `kd`.
3. [SimulationLoop](../tron2_sim/runner.py) holds those parameters between replies. At **each 1 ms physics step** it reads current angles `q` and velocities `dq`, recomputes the torque for each joint and clips it to the model's motor limits.

```text
tau = clip(tau_ff + kp * (q_ref - q) + kd * (dq_ref - dq), tau_min, tau_max)
```

If a load pushes the elbow away from a fixed target, the position and velocity errors change the next torque calculation. The engine integrates the motion, and the new state feeds back into step 1. In a custom scene, map joints by name and disable any additional position drives that would apply a second correction.

| Physics backend | How the engine applies torque and reports state |
| --- | --- |
| [MuJoCo](../tron2_sim/backends/mujoco.py) | Loads the stock MJCF, writes torque to `ctrl`, steps with `mj_step` and reads `qacc` and `qfrc_actuator`. External disturbances enter separately via `qfrc_applied`. |
| [Isaac Sim](../tron2_sim/backends/isaac.py) | Imports an MJCF derivative with a fixed stand for DACH or a floating robot and ground for DAM, removes target markers, disables self-collision and zeros drive gains. CPU PhysX receives motor effort plus disturbance via `set_joint_efforts`. The adapter estimates acceleration from successive velocities and reports the last commanded motor effort, excluding the disturbance. |

### Deciding when an action is complete

`get_joint_state()` reads the latest simulator state cached by the gateway. `get_ee_pose()` reads the plugin's forward kinematics (FK) from `/arm/ee_pose_state`, computed from joint feedback. These snapshots update independently. For the 2 cm move, track the distance to the goal, orientation error and perpendicular distance from the requested line. Choose tolerances and a settling window for your task. For example, [the motion suite](../examples/motion_suite.py) requires position error below 12 mm for 0.4 simulated seconds, then checks final orientation, joint movement and cross-track error.

**Account for the different clocks.** The plugin and the host exchange loop both target 300 Hz. The loop advances at most 12 physics steps per exchange, so simulation time can lag wall time. During the v0.2.0 disturbance probes the host observed distinct motor commands at 98.82 Hz in MuJoCo and 37.59 Hz in Isaac Sim. The separate Servo tests published targets at about 40 Hz.

Once streaming, the bridge raises an error if a motor reply takes over 250 ms or the command receive counter stops advancing for over 250 ms. Each guest serves one motor connection at a time and exits on disconnect by default. The [VM pool](benchmark.md#simulation-time-servo-and-vm-pool) reuses guests and assigns each worker a separate pair of loopback ports.

### Seeing the feedback loop in a disturbance test

[The probe](../tron2_sim/validation.py) applies +8 N·m only to the simulated left elbow from 0.25 to 0.55 simulated seconds while the reference angle stays fixed. The controller's reported left end-effector displacement peaked at 8.17 mm in [MuJoCo](../validation/artifacts/v02-mujoco-probe/metrics.json) and 11.15 mm in [Isaac Sim](../validation/artifacts/v02-isaac-probe/metrics.json). After the load was removed, median displacement over 0.80–0.97 s fell to 0.79 mm and 0.65 mm respectively. The [recorded traces](../validation/README.md) let you compare the reference, actual joint angle and controller FK over time.

## Weekly updates and Ubuntu tests

The [project badges](../README.md) show the firmware and simulator versions from the **last published Ubuntu test run**. Click the firmware badge for the [pinned files and SHA-256 hashes](../runtime/manifest.json). Either simulator badge opens the [test record](../validation/upstream.json), including the UTC timestamp, upstream revisions and maximum settled joint error for each simulator.

A private GitHub Actions workflow runs **every Monday at 00:23 UTC (08:23 Beijing time)**. The maintainer's computer can stay offline.

1. **Check upstream.** A GitHub-hosted job compares the [firmware release](https://www.limxdynamics.com/zh/documents/920624900388032512), package metadata, [SDK guide](https://www.limxdynamics.com/zh/documents/847884267345285120) and four LimX repositories against the published record. It tracks the [arm controller](https://github.com/limxdynamics/tron2_manipulation_controller), [DACH_TRON2A model](https://github.com/limxdynamics/tron2-robot-description), [MuJoCo simulator](https://github.com/limxdynamics/tron2_mujoco_sim) and [low-level SDK](https://github.com/limxdynamics/limxsdk-lowlevel). If nothing changed, the run ends here. The official firmware package supplies the controller and model.
2. **Test on Ubuntu.** A dedicated runner fetches the selected commit, verifies the firmware files and runs the offline tests. Each simulator gets two fresh QEMU guests, one for [10 motion and feedback checks](../examples/motion_suite.py) and one for the [8 N·m elbow disturbance test](../tron2_sim/validation.py). Both must produce passing metrics. An offline runner leaves the job queued.
3. **Publish together.** Once both simulators pass, a GitHub-hosted job commits the test record, all three badges and any compatible firmware changes together. If `main` has advanced, a checksum fails or a test fails, the published version and badges stay unchanged. The next weekly check retries outstanding updates. Incompatible changes require review.

Public pull requests run [offline CI](../.github/workflows/ci.yml) on GitHub-hosted machines. Maintainers can also request a manual Ubuntu retest. Retesting unchanged inputs leaves the published record intact.

## Reproduction and limits

See [verified results](../validation/README.md). The DACH Isaac adapter imports a fixed-base derivative of the official MJCF, strips the ground and target markers, and disables self-collision. MuJoCo loads the stock MJCF. Isaac uses the CPU PhysX backend; physics/geometry parity and a real-time 300 Hz loop are further work.

The validated motion services are the official Arm plugin's MoveJ, MoveP, MoveL, ServoJ and ServoP. The gateway uses the firmware's Move service (wire values 0, 3, 1 respectively) and structured Servo topic. Other subsystems, including head, chassis and end-effector tool calibration, require their own integration. The original controller reports a friction compensation fallback to gravity and payload compensation on the simulation serial.

The repository contains source code and checksum manifests. Official firmware, QEMU guest images, motor binaries, meshes and Isaac Sim are acquired locally. The adapter source is Apache-2.0; upstream assets and software are subject to their respective terms. See [LICENSE](../LICENSE) and [NOTICE](../NOTICE).
