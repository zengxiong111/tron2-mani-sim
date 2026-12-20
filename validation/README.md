# Validation results

The official, checksum-verified V2.8.7 ARM64 plugin was exercised on December 20, 2026 in QEMU 8.2.2 TCG. The Ubuntu host was 24.04.5 LTS (x86-64); the Isaac host had an RTX 5080 and driver 580.196.07. Isaac Sim 5.1.0 used CPU PhysX. The split run used a separate arm64 macOS computer running MuJoCo 3.3.7, connecting to the Ubuntu guest through an SSH tunnel over ZeroTier.

## DAM_TRON2A mobile manipulation

### MuJoCo on Apple Silicon

A separate Apple Silicon run on December 20, 2026 used MuJoCo 3.3.7, QEMU 11.1.4 with HVF and the V2.8.7 Arm guest. The 43 DAM model files extracted from the firmware matched the [upstream XML and meshes](https://github.com/limxdynamics/tron2-robot-description/tree/6c01fc07eb0d004bc9c79a3466bb0542fbe0daf7/tron2a/DAM_TRON2A). The simulator controlled the nine lift, steering and drive motors. The guest controlled the arms.

| Run | Measurement |
| --- | --- |
| [Mobile example](artifacts/dam-mujoco/mobile.json) | Forward 0.286 m, left 0.226 m, turn 0.523 rad. The torso lowered 0.120 m and returned within 0.1 mm of its starting lift coordinate. Final maximum arm joint error was 0.000934 rad. |
| [Arm suite](artifacts/dam-mujoco/motion-suite.json) | All ten Move, Servo and feedback checks passed with zero commanded base velocity. |
| [8 N·m probe](artifacts/dam-mujoco/probe.json) | Left end-effector displacement peaked at 8.31 mm and recovered to 0.89 mm. Maximum settled arm joint error was 0.000154 rad. |

Each recorded run used a fresh guest, ended with `LAB-END status=0` and reported zero MuJoCo warnings. Two earlier TCG runs of the mobile example on this Mac triggered the 250 ms stream timeout. The HVF runs kept the same timeout. These results predate the 0.2 s braking check and include only the final wheel speed.

### Isaac Sim on Ubuntu

On December 20, 2026, the Ubuntu host ran DAM in Isaac Sim 5.1.0 with the V2.8.7 guest. The MJCF importer creates both a robot articulation and a separate `worldBody`. The adapter selects the robot under `/World/TRON2/base_Link`, keeps its floating base and checks all 25 motor names. The guest controls the 16 arm and head channels. The host controls the lift, steering and drive motors.

| Run | Measurement |
| --- | --- |
| [Mobile example](artifacts/dam-isaac/mobile.json) | Forward 0.284 m, left 0.226 m, turn 0.455 rad. The torso lowered 0.120 m and the lift returned within 0.004 mm of zero. Peak wheel speed in the stop window was 0.00744 rad/s. Final maximum arm joint error was 0.000151 rad. |
| [Arm suite](artifacts/dam-isaac/motion-suite.json) | All ten Move, Servo and feedback checks passed with zero commanded base velocity. |
| [8 N·m probe](artifacts/dam-isaac/probe.json) | Left end-effector displacement peaked at 11.13 mm and recovered to a median of 0.76 mm. Maximum settled arm joint error was 0.000131 rad. |

All three DAM runs and a fixed-base DACH probe ended with `LAB-END status=0` in separate guests. Recomputing the settled error from each probe's trace matched its reported value. The DAM probe observed 29.54 distinct commands per second. Isaac Sim's warning count is unavailable (`null`).

An early run with the default ground and TGS reported 0.167 rad/s at the last sample after braking. DAM now uses CPU PhysX with PGS, four velocity iterations and a non-bouncing ground plane with static and dynamic friction set to 1.0. The [mobile example](../examples/mobile.py) checks all four wheel speeds at each control update during the final 0.2 s of braking. The maximum absolute speed must stay below 0.1 rad/s. DACH retains its fixed base and default solver settings.

To reproduce the DAM checks after preparing both models, start a fresh guest with `bash runtime/run_vm.sh` before each command.

```bash
"$ISAAC_PYTHON" -m examples.mobile --backend isaac
"$ISAAC_PYTHON" -m tron2_sim --model dam --backend isaac --probe --out results/dam-isaac-probe
"$ISAAC_PYTHON" -m examples.motion_suite --model dam --backend isaac --out results/dam-isaac-motion.json
```

## v0.2.0 Arm motion suite

The following v0.2.0 results cover the fixed-base DACH model. [Motion suite](../examples/motion_suite.py) runs ten checks consecutively against the original controller in each simulator. Both sessions ended with `LAB-END status=0`.

| Check | Measured metric | MuJoCo | Isaac Sim | Result |
| --- | --- | ---: | ---: | --- |
| MoveJ, dual | Maximum joint error (rad) | 0.001839 | 0.000090 | PASS |
| Joint-state query | Maximum difference from 16-axis plant (rad) | 0.00001380 | 0.00000170 | PASS |
| MoveP, left | TCP position error (mm) | 2.334 | 1.444 | PASS |
| MoveL, dual, two waypoints with blend | Maximum TCP position error (mm) | 1.865 | 0.663 | PASS |
| MoveL, left, speed parameter | TCP position error (mm) | 0.640 | 0.259 | PASS |
| MoveL, right, acceleration parameter | TCP position error (mm) | 0.683 | 0.181 | PASS |
| ServoJ, dual | Maximum joint error (rad) | 0.00000293 | 0.00001902 | PASS |
| ServoJ, left | Maximum joint error (rad) | 0.00000170 | 0.00000703 | PASS |
| ServoP, right | TCP position error (mm) | 0.625 | 0.254 | PASS |
| ServoP, dual | Maximum TCP position error (mm) | 0.647 | 0.258 | PASS |

The duration-based MoveL traversed 30 mm at both end effectors and the firmware accepted a 541-point, 1.8 s blended path. Measured peak cross-track deviations were 1.951 mm in MuJoCo and 1.842 mm in Isaac. The speed- and acceleration-based MoveL cases commanded additional 18 mm motions; all endpoint and cross-track checks passed. Both planners accepted MoveP's 451-point, 1.5 s trajectory.

Each Servo test published 160 target samples in four seconds (about 40 Hz). Servo passes require measured movement and final tracking, independently of publication acknowledgements; the test does not establish a real-time 300 Hz control loop.

[MuJoCo complete suite data](artifacts/mujoco-motion-suite.json) · [Isaac complete suite data](artifacts/isaac-motion-suite.json)

The official SDK describes the public motion semantics, while the firmware archive's `install/share/tron2_manipulation_arm/README.md` documents the Arm plugin's service and topic wire contract.

After the motion gateway upgrade, the original 8 N·m disturbance experiment was repeated on Ubuntu with both engines. Both returned `pass_functional=true`, `perturbation_test.passed=true` and guest exit status 0.

| Engine | 14-axis final 0.2 s max error (rad) | Distinct command rate (Hz) | Evidence |
| --- | ---: | ---: | --- |
| MuJoCo | 0.00000783 | 98.82 | [Metrics](artifacts/v02-mujoco-probe/metrics.json), [trace](artifacts/v02-mujoco-probe/trace.csv) |
| Isaac Sim | 0.00000906 | 37.59 | [Metrics](artifacts/v02-isaac-probe/metrics.json), [trace](artifacts/v02-isaac-probe/trace.csv) |

## v0.1.0 baseline experiments

### MoveJ and external perturbation

Each experiment starts from a measured pose, applies +8 N·m to the simulated left elbow from 0.25 to 0.55 seconds, and submits the two-second MoveJ through the public controller client. All three ARM sessions accepted 601 trajectory points and exited with `LAB-END status=0`.

| Plant | 14-joint final 0.2 s max error (rad) | Distinct command rate (Hz) | Left elbow excursion (rad) | Controller left EE peak / recovery (mm) | Result |
| --- | ---: | ---: | ---: | ---: | --- |
| MuJoCo 3.3.7 | 0.00004383 | 90.13 | 0.01940 | 8.181 / 0.806 | PASS |
| Isaac Sim 5.1.0 | 0.00000937 | 35.22 | 0.02060 | 11.144 / 0.655 | PASS |
| MuJoCo on separate macOS host (ZeroTier) | 0.00000964 | 83.98 | 0.01937 | 8.146 / 0.804 | PASS |

The acceptance criterion for the last 0.2 seconds is 0.03 rad across all 14 arm axes. The controller's end-effector coordinates are its own forward-kinematics output from the state stream. Both MuJoCo runs had zero numeric warnings; Isaac passed finite-state checks and has no directly comparable warning counter.

#### MuJoCo

![MuJoCo disturbance and MoveJ](artifacts/mujoco-probe/feedback.png)

[Metrics](artifacts/mujoco-probe/metrics.json) · [Trace](artifacts/mujoco-probe/trace.csv)

#### Isaac Sim

![Isaac Sim disturbance and MoveJ](artifacts/isaac-probe/feedback.png)

[Metrics](artifacts/isaac-probe/metrics.json) · [Trace](artifacts/isaac-probe/trace.csv)

#### Separate computers

[Metrics](artifacts/split-zerotier/metrics.json) · [Trace](artifacts/split-zerotier/trace.csv) · [Feedback figure](artifacts/split-zerotier/feedback.png)

### Repeated benchmark MoveJ

The [sequence example](../examples/sequence.py) submitted two successive goals in a single guest session. The second goal exercises both arms' shoulder pitch, elbow and wrist yaw channels. Each service response was successful, and the joint states remained within 0.03 rad of each target over a 0.4 s simulated settling window.

| Plant | Goal 1 final maximum error (rad) | Goal 2 final maximum error (rad) |
| --- | ---: | ---: |
| MuJoCo | 0.0003142 | 0.0018254 |
| Isaac Sim | 0.0000261 | 0.0001962 |

[MuJoCo sequence results](artifacts/mujoco-sequence.json) · [Isaac sequence results](artifacts/isaac-sequence.json)

## Interpretation and scope

The simulations exercise the original controller and the shared API. Observed command frequency is a distinct-receive count divided by host elapsed time; it is not the controller's configured 300 Hz update rate. Isaac probe physics advanced 3.684 s in 8.687 s of host wall time. Its model is a fixed-base derivative with self-collision disabled and the original ground/visual markers removed; the MJCF importer also logged geometry-type and USD material-path warnings. The original controller falls back to gravity and payload compensation when usable identified friction parameters are absent.

These tests establish functional connectivity for DACH_TRON2A Arm MoveJ, MoveP, MoveL, ServoJ and ServoP; other controller subsystems, real-time performance, model parity and hardware validation remain open.
