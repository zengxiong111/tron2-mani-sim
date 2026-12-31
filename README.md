# TRON2-Mani-Sim

**English** · [简体中文](README.zh-CN.md) · [Quick preview](#mobile-manipulator-preview) · [Controller](#official-controller-loop) · [Cabinet task](#cabinet-to-table-in-isaac-sim)

Run the official LimX Dynamics TRON 2 dual-arm controller in **MuJoCo** or **Isaac Sim**. Choose the fixed `DACH_TRON2A` or the mobile `DAM_TRON2A` with four independently steered wheels and a lift.

The V2.8.7 Arm plugin runs in an ARM64 QEMU guest. The host simulates the robot and controls the wheels, lift and grippers. [tron2-fast-rua](https://github.com/zengxiong111/tron2-fast-rua) provides the vision policy and issues actions.

[![Supported TRON 2 firmware](validation/badges/firmware.svg)](runtime/manifest.json)
[![MuJoCo on Ubuntu](validation/badges/mujoco.svg)](validation/upstream.json)
[![Isaac Sim on Ubuntu](validation/badges/isaac.svg)](validation/upstream.json)

## Mobile manipulator preview

Start in a fresh directory with Python 3.10+ and Git. Skip the Git steps if you already have matching checkouts. This MuJoCo example uses local PD control for the arms. It runs without firmware, a VM or model weights.

```bash
git clone https://github.com/zengxiong111/tron2-mani-sim.git
git clone https://github.com/limxdynamics/tron2-robot-description.git
git -C tron2-robot-description checkout 0b68a827353edadec31fcbc06a6c731310654a45
cd tron2-mani-sim

python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e '.[mujoco]'
export DAM_XML="$PWD/../tron2-robot-description/tron2a/DAM_TRON2A/xml/robot.xml"
python -m examples.mobile --offline --xml "$DAM_XML"
```

Look for `passed: true` in `results/mobile.json`. The example checks forward and lateral travel, turning, braking, lift motion and arm tracking. Add `--viewer` to watch the run. On macOS launch the viewer with `mjpython`.

## Official controller loop

Follow the [Ubuntu setup guide](docs/setup.md#ubuntu-quick-start) to prepare QEMU and an authorized copy of the V2.8.7 firmware. Add `--model both` to `runtime/prepare.py` on the first build to prepare both DACH and DAM.

1. Run `bash runtime/run_vm.sh` from the repository root.
2. Wait for `Ready. Start the simulation client`. In a second terminal, activate the same environment at the repository root and run the disturbance test.

```bash
python -m tron2_sim --backend mujoco --probe --out results/mujoco-probe
```

Check that `pass_functional` and `perturbation_test.passed` are both `true` in `metrics.json` and that the guest log contains `LAB-END status=0`. Start a fresh guest for each standalone test. For Fast-RUA tasks, the simulation process manages the guest.

## Changchun mobile base control

The [Fast-RUA line branch](https://github.com/zengxiong111/tron2-fast-rua/tree/feature/changchun-line/docs/tron2/changchun) requests `steering_profile` before the first motion to smooth steering. Mani-Sim samples four steering torque commands every millisecond and counts values at or above 9.99 Nm. The 10 Nm hard limit and default control mode are unchanged.

Cold-start trial six completed pick, scan, retreat and `finish()`. Peak commanded torque was **9.001 Nm** across 44,729 monitored steps with no limit hits. The base reversed 174.31 mm. Steering briefly advanced it 7.71 mm in a clear simulated bay allowing 15 mm, up from 5 mm. This result covers one layout. The optional [chassis mass sensitivity test](docs/setup.md#dam-chassis-mass-sensitivity) leaves factory mass values unchanged by default.

## Cabinet to table in Isaac Sim

1. Prepare the [OEM grippers and camera calibration](docs/grippers.md). The head uses a D455 and each wrist has a D405. Supply the camera meshes and private calibration separately.
2. Follow the [live RGB-D guide](validation/isaac-native.md) to export the robot and scene and start the PhysX and RTX camera processes in Isaac Sim 5.1.
3. Launch the [Fast-RUA client](https://github.com/zengxiong111/tron2-fast-rua#cabinet-to-table-in-isaac-sim). Check [`score.success`](validation/isaac-full.md#interpret-the-score) in `trace.jsonl`.

| 500 g workpiece trial | Physics result |
| --- | --- |
| [One instruction with visual grounding](validation/artifacts/dam-isaac/single-task-visual.json) | Transferred and released. Peak lift was 35.3 mm. Settled for 1.145 s. |
| [Direct control with both D405 housings](validation/artifacts/dam-isaac/single-task-d405.json) | No grasp. Peak lift was 0 mm. |
| [Earlier trial with geometric candidates](validation/artifacts/dam-isaac/native-cabinet.json) | Trial 4 completed the transfer. Peak lift was 36.2 mm and the part settled for 1.108 s. |

The trials used one table position, an open cabinet and a fixed head. The OEM MuJoCo scene models the four-bar grippers. The Isaac task approximates the fingers with sliders. See [trial conditions and results](validation/isaac-native.md#cabinet-transfer-results).

## Development and validation

| Goal | References |
| --- | --- |
| Understand motor feedback and timing | [Controller architecture](docs/controller.md) · [Firmware manifest](runtime/manifest.json) |
| Call MoveJ, MoveP, MoveL, ServoJ and ServoP | [Benchmark API](docs/benchmark.md) · [Mobile base API](docs/setup.md#control-from-a-benchmark) |
| Integrate a training environment or review tests | [Isaac Lab](validation/isaac-lab-shared.zh-CN.md) · [Pickup trials](validation/pickup.zh-CN.md) · [Validation records](validation/README.md) |

Simulation only. The adapter uses [Apache-2.0](LICENSE). See [NOTICE](NOTICE) for third-party components.
