# TRON2-Sim

[简体中文](README.zh-CN.md)

A reusable simulation bridge for the **official LimX Dynamics TRON 2 V2.8.7 dual-arm controller**. The original ARM64 controller runs in a disposable QEMU guest while MuJoCo or Isaac Sim advances the robot dynamics on the host. Benchmark code can send joint-space goals through the same Python interface regardless of the simulator.

The pinned source is LimX's [TRON 2 firmware release](https://www.limxdynamics.com/zh/documents/920624900388032512), main software **2.8.7**, released December 14, 2026. The adapter verifies the full official archive and each selected controller and model file. This project uses the DACH_TRON2A configuration with 14 arm joints and two head joints.

```mermaid
flowchart LR
    B[Benchmark] -->|MoveJ / status| C[Python ControllerClient]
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
| Commands | MoveJ with arbitrary 14-axis targets and duration |
| State | Joint position, velocity, acceleration, effort; controller FK feedback |
| Tests | MoveJ trajectory tracking, 8 N·m simulated elbow perturbation, repeated goals |

The software targets isolated simulation only. The guest has no host drive, robot device, or bridged network, and both forwarded ports are bound to host loopback. Use the supplied guest launcher rather than copying any guest scripts onto a robot.

## Ubuntu quick start

On an x86-64 Ubuntu 24.04 workstation:

```bash
sudo apt-get update
sudo apt-get install -y qemu-system-arm cpio curl dpkg python3-venv
git clone https://github.com/zengxiong111/tron2-sim.git
cd tron2-sim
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

For custom simulations, add `--serve` to keep a built-in plant running until interrupted. The control port is independent of the motor stream.

## Benchmark API

After starting the guest and a simulation plant with `--serve`, a benchmark may submit any valid 14-joint goal:

```python
from tron2_sim import ControllerClient

controller = ControllerClient()
controller.wait_ready(timeout=30)
goal = [0.0] * 14
goal[3], goal[10] = -0.22, -0.19
response = controller.move_j(goal, duration=2.0)
print(response)  # official controller service acceptance
```

The move call returns the controller's service response. The simulation must keep exchanging state in parallel and use its measured joint state to determine completion. Goals are validated against the official URDF limits in the guest.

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

Initially the controller may return no command while it negotiates. Keep sending the initial pose. The bridge rejects invalid frames and stops on stale commands. The motor stream is single-client; use separate guests for parallel independent environments.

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

The verification exercises only the dual-arm MoveJ service and measured-state/effort feedback. Additional official APIs (including the release's MoveL addition) need independent implementation and tests. The original controller reports a friction compensation fallback to gravity and payload compensation on the simulation serial.

The repository contains source code and checksum manifests. Official firmware, QEMU guest images, motor binaries, meshes and Isaac Sim are acquired locally. The adapter source is Apache-2.0; upstream assets and software are subject to their respective terms. See [LICENSE](LICENSE) and [NOTICE](NOTICE).
