# Validation results

The release candidate was exercised on December 20, 2026 with the official, checksum-verified V2.8.7 ARM64 plugin in QEMU 8.2.2 TCG. The Ubuntu host was 24.04.5 LTS (x86-64); the Isaac host had an RTX 5080 and driver 580.196.07. Isaac Sim 5.1.0 used CPU PhysX. The split run used a separate arm64 macOS computer running MuJoCo 3.3.7, connecting to the Ubuntu guest through an SSH tunnel over ZeroTier.

## MoveJ and external perturbation

Each experiment starts from a measured pose, applies +8 N·m to the simulated left elbow from 0.25 to 0.55 seconds, and submits the two-second MoveJ through the public controller client. All three ARM sessions accepted 601 trajectory points and exited with `LAB-END status=0`.

| Plant | 14-joint final 0.2 s max error (rad) | Distinct command rate (Hz) | Left elbow excursion (rad) | Controller left EE peak / recovery (mm) | Result |
| --- | ---: | ---: | ---: | ---: | --- |
| MuJoCo 3.3.7 | 0.00004383 | 90.13 | 0.01940 | 8.181 / 0.806 | PASS |
| Isaac Sim 5.1.0 | 0.00000937 | 35.22 | 0.02060 | 11.144 / 0.655 | PASS |
| MuJoCo on separate macOS host (ZeroTier) | 0.00000964 | 83.98 | 0.01937 | 8.146 / 0.804 | PASS |

The acceptance criterion for the last 0.2 seconds is 0.03 rad across all 14 arm axes. The controller's end-effector coordinates are its own forward-kinematics output from the state stream. Both MuJoCo runs had zero numeric warnings; Isaac passed finite-state checks and has no directly comparable warning counter.

### MuJoCo

![MuJoCo disturbance and MoveJ](artifacts/mujoco-probe/feedback.png)

[Metrics](artifacts/mujoco-probe/metrics.json) · [Trace](artifacts/mujoco-probe/trace.csv)

### Isaac Sim

![Isaac Sim disturbance and MoveJ](artifacts/isaac-probe/feedback.png)

[Metrics](artifacts/isaac-probe/metrics.json) · [Trace](artifacts/isaac-probe/trace.csv)

### Separate computers

[Metrics](artifacts/split-zerotier/metrics.json) · [Trace](artifacts/split-zerotier/trace.csv) · [Feedback figure](artifacts/split-zerotier/feedback.png)

## Repeated benchmark MoveJ

The [sequence example](../examples/sequence.py) submitted two successive goals in a single guest session. The second goal exercises both arms' shoulder pitch, elbow and wrist yaw channels. Each service response was successful, and the joint states remained within 0.03 rad of each target over a 0.4 s simulated settling window.

| Plant | Goal 1 final maximum error (rad) | Goal 2 final maximum error (rad) |
| --- | ---: | ---: |
| MuJoCo | 0.0003142 | 0.0018254 |
| Isaac Sim | 0.0000261 | 0.0001962 |

[MuJoCo sequence results](artifacts/mujoco-sequence.json) · [Isaac sequence results](artifacts/isaac-sequence.json)

## Interpretation and scope

The simulations exercise the original controller and the shared API. Observed command frequency is a distinct-receive count divided by host elapsed time; it is not the controller's configured 300 Hz update rate. Isaac probe physics advanced 3.684 s in 8.687 s of host wall time. Its model is a fixed-base derivative with self-collision disabled and the original ground/visual markers removed; the MJCF importer also logged geometry-type and USD material-path warnings. The original controller falls back to gravity and payload compensation when usable identified friction parameters are absent.

These tests establish functional connectivity for DACH_TRON2A MoveJ; they leave real-time performance, model parity, other motion services and hardware validation open.
