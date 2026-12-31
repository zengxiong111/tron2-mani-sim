# Controller setup and mobile base

**English** · [简体中文](setup.zh-CN.md) · [Project home](../README.md)

The default build prepares the fixed DACH model. Add `--model both` to the `runtime/prepare.py` command for DACH and mobile DAM together. If the guest already exists, [add DAM separately](#try-the-mobile-model). For Fast-RUA tasks, the simulation process starts the guest after preparation.

## Ubuntu quick start

Use x86-64 Ubuntu 24.04. If you completed the preview, install the system dependencies below and continue at the firmware download in your active environment.

```bash
sudo apt-get update
sudo apt-get install -y git qemu-system-arm cpio curl dpkg python3-venv
git clone https://github.com/zengxiong111/tron2-mani-sim.git
cd tron2-mani-sim
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e '.[mujoco]'
```

Obtain the authorized official main software archive from the [firmware release page](https://www.limxdynamics.com/zh/documents/920624900388032512). The package must match the pinned release exactly.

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

Omit `--probe` for MoveJ-only validation. Each run writes `trace.csv` and `metrics.json`. The guest writes `runtime/results/session-*/arm.log`; success requires both `pass_functional: true` and `LAB-END status=0`. The probe additionally requires `perturbation_test.passed: true`. Start a new guest for each standalone run.

For an external benchmark, use `--serve` to keep a built-in plant running for the guest session. To run the live regression for all five motion interfaces, start a fresh guest for each backend.

```bash
python -m examples.motion_suite --backend mujoco --out results/mujoco-motion.json
# For a fresh Isaac guest:
"$ISAAC_PYTHON" -m examples.motion_suite --backend isaac --out results/isaac-motion.json
```

## Mobile manipulator

Use `--model dam` for the [DAM_TRON2A](https://github.com/limxdynamics/tron2-robot-description/tree/0b68a827353edadec31fcbc06a6c731310654a45/tron2a/DAM_TRON2A) with four independently steered wheels and a lift. The 16 arm and head channels still use the V2.8.7 Arm guest. A [host-side simulation controller](../tron2_sim/mobile.py) computes the nine extra motor efforts from steering angle, wheel speed and lift feedback. Its gains and lift slew rate are simulation settings. The Ubuntu badges on the project home page cover DACH only.

### DAM with four-bar grippers

Prepare the [OEM grippers](grippers.md) and the guest from the quick start. Pass [DAM](https://github.com/limxdynamics/tron2-robot-description/tree/0b68a827353edadec31fcbc06a6c731310654a45/tron2a/DAM_TRON2A) `xml/robot.xml` or the matching firmware file `runtime/build/DAM_TRON2A/xml/robot.xml` to `OEMRuntime(dam_xml=path)`. Keep the sibling meshes directory. Use `mirror=True` to swap the cubes. The DAM floating base, lift and chassis replace the DACH pedestal while retaining the arms, welded head, cameras and four-bar grippers. Mani-Sim drives nine mobile motors and the guest controls 14 arm joints.

`driver.drive(vx, vy, wz, lift, n)` accepts forward and left chassis velocities (m/s), yaw rate (rad/s) and a slide target (m, positive lowers the torso). It holds for n intervals of 40 ms then brakes for 0.8 s. In DAM traces the cube and `hand_world` use world coordinates. Ordinary hand feedback remains in `base_Link`. See the [Fast-RUA commands](https://github.com/zengxiong111/tron2-fast-rua/blob/main/docs/tron2/setup.md#dam-mobile-manipulator).

### Cabinet and Isaac Sim cross-check

Set `TRIAL` to the matching Fast-RUA cabinet episode, with `DAM_XML` and the same camera calibration. Export needs usd-core and SciPy. Omit `--trial` for the cabinet alone. Run the last command with Isaac Sim 5.1 Python in the export directory. PhysX simulates the free part and two jaw hulls tracking measured references, with 17 N inward per jaw on CLOSE. It does not rerun the model or whole-body controller. Use `JAW_MODE=kinematic` for position-only replay. The separate `replay.usdc` visualizes the Mani-Sim run.

```bash
python -m examples.cabinet_usd --out results/rack --trial "$TRIAL" --dam-xml "$DAM_XML"
python -m examples.cabinet_replay --out results/rack --trial "$TRIAL" --dam-xml "$DAM_XML"
(cd results/rack && CABINET_GPU=0 "$ISAAC_PYTHON" ../../examples/cabinet_isaac.py)
```

### Try the mobile model

With the MuJoCo extra installed, use an existing firmware archive to add the 43 verified model files alongside DACH. For a fresh build with both models and the guest, replace `--part pc --model dam` with `--model both`.

```bash
python runtime/prepare.py --part pc --model dam --firmware robot-tron2-r-2.8.7.20261208101919.tar.gz
python -m examples.mobile --offline --viewer
```

For a headless run, omit `--viewer`. On macOS use `mjpython` for the viewer. Without firmware, pass `--xml /path/to/tron2-robot-description/tron2a/DAM_TRON2A/xml/robot.xml` to the offline example. Keep the adjacent `meshes/` directory. Offline mode uses local arm PD and gravity compensation.

To drive while the official Arm plugin executes MoveJ, start a fresh guest for each run. On Apple Silicon, `USE_HVF=1 bash runtime/run_vm.sh` enables hardware acceleration.

```bash
# MuJoCo
python -m examples.mobile

# Isaac Sim 5.1 on Ubuntu
"$ISAAC_PYTHON" -m examples.mobile --backend isaac
```

The [example](../examples/mobile.py) checks forward travel, lateral travel, yaw, braking, lift travel and arm error. It records the final wheel speed and the highest absolute wheel speed sampled across all four wheels during the last 0.2 s of braking. The peak must stay below 0.1 rad/s. Compare `results/mobile.json` with the [MuJoCo and Isaac Sim results](../validation/README.md#dam_tron2a-mobile-manipulation).

### Control from a benchmark

Start a fresh guest and run `python -m tron2_sim --backend mujoco --model dam --serve`. The simulation host listens on loopback port 28481 for the base (override with `--mobile-port`). The guest's arm ports and messages stay unchanged. Run the following on the simulation host with the arm ports accessible.

```python
import time
from tron2_sim import ControllerClient, MobileClient

arm = ControllerClient()
arm.wait_ready()
base = MobileClient()
base.set_lift(0.12)
try:
    base.set_velocity(0.15, 0.0, 0.0)
    time.sleep(1.0)
finally:
    base.set_velocity(0.0, 0.0, 0.0)
state = base.state()
print(state.chassis_pose, state.base_pose, state.lift, state.wheel_speeds)
```

- Velocity commands persist until changed. The axes are forward and left in m/s and counterclockwise yaw in rad/s, relative to the chassis. Use measured poses to check travel and allow time to brake.
- `set_lift` targets the MJCF `lift_Joint` coordinate, 0 to 0.611 m. **Larger values lower the torso** when the wheels are grounded. Check arm clearance before lowering. Hanging grippers can hit the chassis before the joint limit.
- `chassis_pose` and `base_pose` are world-frame poses of `chassis_Link` and the moving torso `base_Link`, each in xyz + wxyz order. Arm Cartesian commands and `get_ee_pose()` remain relative to `base_Link`. Steering angles and wheel speeds use front left, front right, rear left, rear right order.
- In your own loop use `create_plant("mujoco", model="dam")` from `tron2_sim.backends` and call the same methods on `plant.mobile`. Continue calling `SimulationLoop.tick()`. The ordinary `--probe`, `examples.sequence` and `examples.motion_suite` accept `--model dam` with the chassis commanded to rest.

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

## DAM chassis mass sensitivity

Use the prepared OEM grasper assets and the pinned DAM XML. The audit measures wheel spacing, mass, center of mass and the tensor about that center in chassis axes at zero steering. USD export additionally needs usd-core.

The [LimX guide, §1.4](https://www.limxdynamics.com/zh/documents/913377538636648448?product=all) lists 50–55 kg curb weight. Its assembly boundary remains unconfirmed. The original chassis subtree weighs 16.404 kg, excluding the 31.316 kg lift stand. In USD the fixed links merge into the stand. Count wheel modules once and subtract the stand mass when comparing totals.

The 52.5 kg example assumes the published range applies to the chassis subtree. This is a simulation sensitivity test only. The option sets the target total by scaling the fixed chassis mass and principal moments at constant shape, preserving wheel, sensor and stand parameters. Omit it to retain factory values. The same keyword `chassis_mass_kg` is available in `build_oem_scene` and `OEMRuntime`. Keep the test USD separate from the default scene.

```bash
python -m examples.audit_dam --dam-xml "$DAM_XML"
python -m examples.audit_dam --dam-xml "$DAM_XML" --chassis-mass-kg 52.5
python -m examples.export_isaac_oem --dam-xml "$DAM_XML" --chassis-mass-kg 52.5 --out results/sensitivity/robot.usdc
```
