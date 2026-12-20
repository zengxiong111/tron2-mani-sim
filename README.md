# TRON2-Mani-Sim

[简体中文](README.zh-CN.md)

A reusable simulation bridge for the **official LimX Dynamics TRON 2 V2.8.7 dual-arm controller**. The original ARM64 controller runs in a disposable QEMU guest while MuJoCo or Isaac Sim advances the robot dynamics on the host. Benchmark code can submit joint and Cartesian Move goals, stream Servo targets, and query measured state through the same Python interface regardless of the simulator.

The pinned source is LimX's [TRON 2 firmware release](https://www.limxdynamics.com/zh/documents/920624900388032512), main software **2.8.7**, released December 14, 2026. The adapter verifies the full official archive and each selected controller and model file. This project uses the DACH_TRON2A configuration with 14 arm joints and two head joints.

```mermaid
flowchart LR
    B[Benchmark] -->|Move / Servo / measured state| C[Python ControllerClient]
    C -->|TCP 28479| G[Isolated ARM64 guest]
    G -->|MROS| A[Official V2.8.7 Arm plugin]
    A -->|position, velocity, feedforward, PD gains| G
    G <-->|TCP 28477: joint state and motor command| M[MotorBridge]
    M <--> P[MuJoCo / Isaac Sim / custom plant]
```

## Supported scope

| Component | Support |
| --- | --- |
| Controller | Official V2.8.7 ARM64 dual-arm plugin |
| Simulator | MuJoCo 3.3.7; Isaac Sim 5.1.0 with CPU PhysX |
| Joint order | Left arm 7, right arm 7, head pitch, head yaw |
| Commands | MoveJ, MoveP, MoveL (including multi-waypoint blending), ServoJ, ServoP |
| Arm groups | 0 = left, 1 = right, 2 = dual |
| State | Joint position, velocity, acceleration, effort; controller FK position and orientation |
| Tests | Live Move/Servo suite, 8 N·m simulated elbow perturbation, repeated goals |

The software targets isolated simulation only. The guest has no host drive, robot device, or bridged network, and both forwarded ports are bound to host loopback. Use the supplied guest launcher rather than copying any guest scripts onto a robot.

## Ubuntu quick start

On an x86-64 Ubuntu 24.04 workstation:

```bash
sudo apt-get update
sudo apt-get install -y qemu-system-arm cpio curl dpkg python3-venv
git clone https://github.com/zengxiong111/tron2-mani-sim.git
cd tron2-mani-sim
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e '.[mujoco]'
```

Obtain the authorized official main software archive from the firmware release page. The package must match the pinned release exactly:

```bash
curl -fL --retry 3 -o robot-tron2-r-2.8.7.20261208101919.tar.gz \
  https://oss.limxdynamics.com/uploads/download/2026/12/14/robot-tron2-r-2.8.7.20261208101919.tar.gz
python runtime/prepare.py --firmware robot-tron2-r-2.8.7.20261208101919.tar.gz
```

The archive SHA-256 is `79da6d7ef144803e5cb2b62dc765e3eb10d970356d6f719b0ecf357c017f4ae4`. The preparation script extracts 33 controller files and 28 model files and assembles the guest from 29 checksum-verified Debian ARM64 packages. It also supports a verified `--install` directory and an offline `--debs-cache` directory. The generated assets and binaries are local dependencies.

**Upgrading from v0.1.0:** the repository and Python distribution are now named `tron2-mani-sim`; Python imports remain `tron2_sim`. Use a fresh Python environment or uninstall the previous `tron2-sim` distribution before installing. Move the previous `runtime/build` directory aside and rerun preparation so the guest contains the new motion gateway.

Start the guest in terminal A:

```bash
bash runtime/run_vm.sh
```

Wait for `Ready. Start the simulation client` and then run the MuJoCo client in terminal B:

```bash
source .venv/bin/activate
python -m tron2_sim --backend mujoco --probe --out results/mujoco-probe
```

For Isaac Sim 5.1, use its Python environment and install this adapter (the environment must already have Isaac Sim and NumPy). Launch a fresh guest, then:

```bash
ISAAC_PYTHON=/path/to/isaac/python
"$ISAAC_PYTHON" -m pip install -e . --no-deps
"$ISAAC_PYTHON" -m tron2_sim --backend isaac --probe --out results/isaac-probe
```

Omit `--probe` for MoveJ-only validation. Each run writes `trace.csv` and `metrics.json`. The guest writes `runtime/results/session-*/arm.log`; success requires both `pass_functional: true` and `LAB-END status=0`. The probe additionally requires `perturbation_test.passed: true`. A guest serves one motor stream and exits after disconnect. Start a new guest for each independent episode.

For custom simulations, add `--serve` to keep a built-in plant running until interrupted. The control port is independent of the motor stream. The live regression for all five motion interfaces can be run with a fresh guest:

```bash
python -m examples.motion_suite --backend mujoco --out results/mujoco-motion.json
# For a fresh Isaac guest:
"$ISAAC_PYTHON" -m examples.motion_suite --backend isaac --out results/isaac-motion.json
```

## Benchmark API

If the controller guest already runs on a separate terminal or computer, install the client into an existing benchmark environment:

```bash
python -m pip install "tron2-mani-sim @ git+https://github.com/zengxiong111/tron2-mani-sim.git@v0.2.0"
```

The guest build and launcher are supplied by the repository checkout.

After starting the guest and a simulation plant with `--serve`, a benchmark may submit joint and Cartesian goals:

```python
from tron2_sim import ControllerClient

controller = ControllerClient()
controller.wait_ready(timeout=30)
goal = [0.0] * 14
goal[3], goal[10] = -0.22, -0.19
response = controller.move_j(goal, duration=2.0)
print(response)  # official controller service acceptance
```

All Move calls return the official controller's service response. The simulation must keep exchanging state in parallel and use measured state to determine completion. Goals are validated against the official URDF limits in the guest and the controller applies its own constraints.

### Motion interfaces

| Python method | Payload and semantics |
| --- | --- |
| `move_j(positions, duration, target_group=2)` | 7 or 14 arm joint angles, radians |
| `move_p(poses, duration, target_group=2)` | Cartesian endpoint planning |
| `move_l(poses, duration, target_group=2)` | Cartesian straight-path planning |
| `move_l_waypoints(waypoints)` | Multiple Cartesian waypoints with timing and blending radius |
| `servo_j(positions, target_group=2)` | Stream joint-space servo targets |
| `servo_p(poses, target_group=2)` | Stream Cartesian servo targets |
| `get_joint_state()` | Latest 16-channel simulator feedback |
| `get_ee_pose()` | Measured controller FK, shape (2,7), in the `base_Link` frame |

Cartesian poses use `[x,y,z,qw,qx,qy,qz]` in metres and scalar-first quaternion order. Dual-arm targets are flattened left then right; a single arm uses its own seven values and the corresponding group. Consult the official [V2.8.7 SDK guide](https://www.limxdynamics.com/en/documents/856848486581276672).

```python
# Start from a reachable, settled pose. Keep the motor stream active during planning.
poses = controller.get_ee_pose()
left = poses[0].copy()
left[0] += 0.02
controller.move_l(left, duration=1.0, target_group=0)
```

To construct multiple MoveL waypoints, use `tron2_sim.motion.cartesian_waypoint` with exactly one positive timing field (`execution_duration`, `execution_speed`, or `execution_acc`), and the desired `blending_radius`. A single waypoint can also be requested with `move_l(left, target_group=0, speed=0.04)` or `move_l(left, target_group=0, acceleration=0.2)`. See [the motion suite](examples/motion_suite.py).

### Servo streaming

Use a persistent control connection for streaming. Wait until the prior Move has completed using measured state; Move has priority over Servo in the original plugin.

```python
import time

controller.wait_ready(servo=True)
current = list(controller.get_joint_state().positions[:14])
with controller.servo_stream() as servo:
    start = time.monotonic()
    for i in range(80):
        q = current.copy()
        q[3] -= 0.04 * i / 79
        servo.servo_j(q)
        time.sleep(max(0, start + (i + 1) / 40 - time.monotonic()))
```

Servo calls acknowledge publication into the official MROS topic. Use measured state to assess motion. The guest runs only the Arm plugin, so ServoJ uses its 7/14 arm channels and the firmware-configured filter; the two head channels remain in motor feedback. The external SDK's 16-channel ServoJ and head-motion service require a head controller. The official SDK recommends 300 Hz; the live example was verified at 40 Hz command publication, subject to host timing.

For a custom benchmark scene, use the motor bridge directly. Supply the following data in `tron2_sim.NAMES` order in radians, rad/s, rad/s², and N·m. The returned command evaluates the controller's feedforward plus PD effort and clips it to the plant motor limits:

```python
from tron2_sim import JointState, MotorBridge

with MotorBridge() as bridge:
    # q, dq, ddq, tau_actual come from your simulator (16 elements each).
    feedback = bridge.exchange(JointState(q, dq, ddq, tau_actual))
    if feedback.command is not None:
        tau = feedback.command.effort(q, dq, effort_limits)  # shape (16, 2)
        # Apply tau at the physics step, then send the next measured state.
```

Initially the controller may return no command while it negotiates. Keep sending the initial pose. The bridge rejects invalid frames and stops on stale commands. The motor stream is single-client; use separate guests for parallel independent environments. To select alternate host ports, set `HIL_STATE_PORT` and `HIL_CONTROL_PORT` in `runtime/run_vm.sh` and pass the corresponding ports to `MotorBridge` and `ControllerClient`.

See [the repeated-goal example](examples/sequence.py) for an end-to-end custom benchmark loop.

```bash
# Start a fresh guest first.
python -m examples.sequence --backend mujoco --out results/mujoco-sequence.json
```

## Separate controller and simulator computers

Start the guest on an authorized Ubuntu controller computer. Prepare the model on the simulation computer using `python runtime/prepare.py --part pc --firmware <archive>`. Forward both host-loopback ports over SSH:

```bash
ssh -N -o ExitOnForwardFailure=yes \
  -L 127.0.0.1:28478:127.0.0.1:28477 \
  -L 127.0.0.1:28480:127.0.0.1:28479 user@controller-host
```

From the simulation computer, while that tunnel is running:

```bash
python -m tron2_sim --backend mujoco --port 28478 --control-port 28480 \
  --probe --out results/split-probe
```

The QEMU port forwards and SSH forwards are bound to loopback on their respective computers. A private overlay network such as ZeroTier can carry the SSH connection.

## Reproduction and limits

See [verified results](validation/README.md). The Isaac adapter imports a fixed-base derivative of the official MJCF, strips the ground and target markers, and disables self-collision. MuJoCo loads the stock MJCF. Isaac uses the CPU PhysX backend; physics/geometry parity and a real-time 300 Hz loop are further work.

The validated motion services are the official Arm plugin's MoveJ, MoveP, MoveL, ServoJ and ServoP. The gateway uses the firmware's Move service (wire values 0, 3, 1 respectively) and structured Servo topic. Other subsystems, including head, chassis and end-effector tool calibration, require their own integration. The original controller reports a friction compensation fallback to gravity and payload compensation on the simulation serial.

The repository contains source code and checksum manifests. Official firmware, QEMU guest images, motor binaries, meshes and Isaac Sim are acquired locally. The adapter source is Apache-2.0; upstream assets and software are subject to their respective terms. See [LICENSE](LICENSE) and [NOTICE](NOTICE).
