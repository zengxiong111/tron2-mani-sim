# TRON2-Mani-Sim

**English** · [简体中文](README.zh-CN.md)

[![Supported TRON 2 firmware](validation/badges/firmware.svg)](runtime/manifest.json)
[![MuJoCo on Ubuntu](validation/badges/mujoco.svg)](validation/upstream.json)
[![Isaac Sim on Ubuntu](validation/badges/isaac.svg)](validation/upstream.json)

[OEM grippers](#reproduce-the-oem-four-bar-grippers) · [Dynamic grasping](#dynamic-oem-grasping) · [Isaac cabinet transfer](#cabinet-to-table-in-isaac-sim) · [How it works](#how-the-controller-works) · [Ubuntu quick start](#ubuntu-quick-start) · [Mobile manipulator](#mobile-manipulator) · [Benchmark API](#benchmark-api) · [Weekly updates](#weekly-updates-and-ubuntu-tests) · [Validation](validation/README.md)

A reusable simulation bridge for the **official LimX Dynamics TRON 2 V2.8.7 dual-arm controller**. The original ARM64 controller runs in a disposable QEMU guest while MuJoCo or Isaac Sim advances the robot dynamics on the host. Benchmark code can submit joint and Cartesian Move goals, stream Servo targets, and query measured state through the same Python interface regardless of the simulator.

The pinned source is LimX's [TRON 2 firmware release](https://www.limxdynamics.com/zh/documents/920624900388032512), main software **2.8.7**, released December 14, 2026. The adapter verifies the full official archive and each selected controller and model file. The default DACH_TRON2A and optional DAM_TRON2A share 14 arm joints and two head joints.

**Pickup and training integration.** See the [P0 and P1 validation report (Chinese)](validation/pickup.zh-CN.md).
After preparing the DACH model and guest, run `python -m examples.tron2_pickup --obstruct` for physical contact, a verified stop, a retreat and a lift. Add `--rgbd` for synchronized head and wrist cameras. For a host-provided scene, see the [Isaac Lab loop](examples/embedded_isaac_lab.py). The [RTX 5080 report](validation/isaac-robodojo.zh-CN.md) covers the standalone Lab test, both arms in General Pickup and a scripted scissors grasp on the original layout.

**Related repositories.** The [RoboDojo fork](https://github.com/zengxiong111/tron2-robodojo/tree/tron2) owns the TRON2 scene, gripper fixture and task scoring. The [Fast-RUA fork](https://github.com/zengxiong111/tron2-fast-rua/tree/main) runs the pickup through a native stateful environment and records the reward. Use `main` for Mani-Sim and Fast-RUA, and `tron2` for RoboDojo.

The [fixed-camera report](https://github.com/zengxiong111/tron2-robodojo/blob/tron2/VISION.zh-CN.md) includes raw RGB-D frames and SAM3 localization. The [model trials](https://github.com/zengxiong111/tron2-fast-rua/blob/main/VISION.zh-CN.md) pair Fast-RUA-4B-SFT decisions with the executed commands and official rewards. The gripper starts aligned with the scissors and the lift path is fixed.

The [two-turn pickup trials](https://github.com/zengxiong111/tron2-fast-rua/blob/main/TURNS.zh-CN.md) use finger geometry to check the close decision, then request another decision from a fresh frame before lifting. The [shared Isaac Lab world](validation/isaac-lab-shared.zh-CN.md) separately tests a selective DACH reset and controller fault recovery while other robots continue stepping.

## Cabinet to table in Isaac Sim

### One instruction with Fast-RUA

With the two LimX D405 housings and brackets installed, the [500 g rerun](validation/artifacts/dam-isaac/single-task-d405.json) ended with **0 mm lift**. Both cameras cleared their housings at all 15 exposures. Of the [14 model decisions](https://github.com/zengxiong111/tron2-fast-rua/blob/main/docs/tron2/single-task-d405.json), 12 changed or repeated a gripper setting. Two pixel commands pointed to a cabinet rail and the back panel. Motion checks rejected both. The model issued no base command.

[Three earlier trials](validation/artifacts/dam-isaac/single-task.json) used the same open cabinet, 500 g workpiece, table and calibrated cameras as the earlier transfer. **None reached a grasp.** The model issued no base motion. The part rose 0 mm in every trial. See the [single-instruction client and input controls](https://github.com/zengxiong111/tron2-fast-rua/blob/main/docs/tron2/single-task.md) and [model replies](https://github.com/zengxiong111/tron2-fast-rua/blob/main/docs/tron2/single-task-run.json).

The [physics evaluator](validation/isaac-full.md#interpret-the-score) times each hand's two pad contacts independently. Either hand can extract the part. The bridge withholds contact identity, part poses and scores from the policy.

### Earlier transfer with geometric guidance

The mobile TRON2 used its left gripper to take a **500 g metal part** from an open cabinet and place it on a side table sampled at scene generation. Mani-Sim runs the official V2.8.7 dual-arm controller and closes the feedback loops for the wheels, lift and fingers. Isaac Sim 5.1 advances the floating robot and free workpiece in PhysX at 1 ms intervals.

1. Follow the [live RGB-D guide](validation/isaac-native.md) to export the scene and start the physics and RTX camera processes. Select the deployment calibration bundle to match the trial. Omit `--seed` to sample a new table position.
2. Start [Fast-RUA's native cabinet client](https://github.com/zengxiong111/tron2-fast-rua/blob/main/docs/tron2/native-cabinet.md). The head and both wrists share one exposure step. The bridge keeps simulator object poses, table coordinates and scores private.
3. Check `score.success` in `trace.jsonl` against the [placement criteria](validation/isaac-full.md). The part must clear the cabinet while held, leave both fingers and settle within the table boundary for at least 0.5 s.

The [fourth trial](validation/artifacts/dam-isaac/native-cabinet.json) reached **36.2 mm** of lift and finished with **66.3 mm** of clearance to the nearest table edge after **1.108 s** of stable placement. The first three development attempts did not complete the task. All four used one sampled layout, a fixed head and a sliding-finger approximation. The minimum left wrist optical center clearance to the guard was 101.8 mm at 40 ms sampling intervals. This check excludes the housing and motion between samples.

## Reproduce the OEM four-bar grippers

The [kinematic model](tron2_sim/oem_gripper.py) follows the collision preview in [Fast-RUA-TRON2 at 67b8b5f](https://github.com/bcTiann/Fast-RUA-TRON2/tree/67b8b5ffa7c4a6dbe4f1d0c485ed43976e578ef0). It verifies the SHA-256 hashes of the manifest, `robot_grasper.xml` and all 40 STL files. Meshes are distributed separately. Skip cloning, downloading and setting environment variables if the complete model is already in `runtime/build/oem/DACH_TRON2A`.

Run from the root of this repository in an activated Python environment. If the deployment repository is missing, prepare a new sibling checkout with these two commands.

```bash
git clone https://github.com/bcTiann/Fast-RUA-TRON2.git ../Fast-RUA-TRON2
git -C ../Fast-RUA-TRON2 checkout 67b8b5ffa7c4a6dbe4f1d0c485ed43976e578ef0
```

Run the five-opening sweep and tests below. For the dual-arm rehearsal, continue with [Fast-RUA's gripper preview](https://github.com/zengxiong111/tron2-fast-rua/blob/main/README.md#oem-gripper-preview).

```bash
python -m pip install -e '.[mujoco]'
export REAL="$PWD/../Fast-RUA-TRON2"
python "$REAL/harness/scripts/tron2/fetch_mujoco_assets.py"
export TRON2_OEM_ROOT="$REAL/harness/src/rua_harness/assets/tron2/DACH_TRON2A"
python -m examples.oem_gripper --offset-mm 30
python -m unittest discover -s tests -p 'test_oem_gripper.py' -v
```

The [example](examples/oem_gripper.py) reports both arms' fingertips, grasp points and rigid mesh gaps at five openings. Use 30 mm for the six-chapter prompt or `--offset-mm 42` for v1. Rigid gaps range from about 7.79 to 78.04 mm. Encoder width and object retention require separate measurements.

This preview prescribes linkage poses without a VM, soft pads or grip forces. Use `load_oem_model(cameras=True, tabletop=True)` for three cameras and fixed blocks. Existing pickup tasks keep their parallel sliders.

### Head and wrist cameras

The [LimX grasper URDF](https://github.com/limxdynamics/tron2-robot-description/tree/0b68a827353edadec31fcbc06a6c731310654a45/tron2a/DACH_TRON2A) includes each D405 and its bracket in `wrist_roll_L_Link_cam.STL` and `wrist_roll_R_Link_cam.STL`. The [loader](tron2_sim/oem_wrist.py) verifies the files and extracts just those components. It keeps the brackets in the factory wrist frames and aligns each housing to the measured optical mount. Colors and dark glass are illustrative. The [deployment collision boxes](https://github.com/bcTiann/Fast-RUA-TRON2/blob/67b8b5ffa7c4a6dbe4f1d0c485ed43976e578ef0/harness/src/rua_harness/real/tron2/self_collision.py#L121-L145) measure 42 × 42 × 23 mm for the housing and 104.5 × 45 × 14.1 mm for the bracket. They add no mass to the OEM wrist. No image rotation is applied.

Point `TRON2_DACH_MESHES` at the original `tron2a/DACH_TRON2A/meshes` directory or use `DAM_XML` from the same checkout. Without either camera STL in the automatic search paths, the visual model uses boxes. An incomplete or mismatched pair, or an invalid explicit directory, stops the build.

The three RGB-D views accept the [deployment calibration bundle](https://github.com/bcTiann/Fast-RUA-TRON2/blob/67b8b5ffa7c4a6dbe4f1d0c485ed43976e578ef0/harness/src/rua_harness/real/tron2/calibration.py). Set `TRON2_CAMERA_BUNDLE` to `calibration_bundle.json` and keep the original intrinsic and extrinsic JSON files beside it. Calibration data stays outside Git. After explicit selection, discovery checks the default path below and then `~/.local/share/tron2/active/sp_vision/data/final_calibration_20261209/calibration_bundle.json`. Missing automatic paths select nominal geometry. Invalid explicit paths fail. Set `TRON2_CAMERA_BUNDLE=nominal` for nominal 15° housings and approximate optics.

`head`, `left_wrist` and `right_wrist` follow the head pitch and two wrist roll links. Poses use exposure-time joints and calibration offsets. Rectified frames use color-camera intrinsics and optical Z depth in metres. Optical axes point right, down and forward. The simulated DAM shares DACH upper-body mounts and uses the moving `base_Link` transform. A different physical unit needs its own calibration.

```bash
export TRON2_CAMERA_BUNDLE="$HOME/tron2_camera_calibration/sp_vision/data/final_calibration_20261209/calibration_bundle.json"
python -c 'from tron2_sim.oem_gripper import load_oem_model; from tron2_sim.oem_camera import camera_profile; print(camera_profile(load_oem_model(cameras=True)))'
```

## Dynamic OEM grasping

The [dynamic scene](tron2_sim/oem_dynamics.py) fixes the base and head, keeps the four-bar linkages and gives the red cube a free joint. [OEMRuntime](tron2_sim/oem_runtime.py) runs the stock V2.8.7 Arm plugin inside QEMU. A physics thread applies arm efforts and gripper drive torques at 1 ms simulation steps, including during perception. Only the controller guest runs the arm firmware. Finger speed, torque limits and contact parameters are simulated.

Prepare the meshes above and follow the [Ubuntu setup](#ubuntu-quick-start) through `runtime/prepare.py`. The VM pool starts its own guest. On Apple Silicon set `export USE_HVF=1` before testing.

```bash
TRON2_RUN_OEM_VM=1 python -m unittest discover -s tests -p 'test_oem*.py' -v
```

For camera-guided pickup, the open-hand control and pick-and-place, follow the [Fast-RUA Harness instructions](https://github.com/zengxiong111/tron2-fast-rua/blob/main/README.md#controller-driven-pickup). `OEMRuntime.snapshot()` includes private object measurements for evaluation. Keep them out of policy inputs. The existing parallel-gripper benchmark is independent.

## Compare observations with deployment

The [read-only helpers](tron2_sim/deployment.py) follow [Fast-RUA-TRON2 at 67b8b5f](https://github.com/bcTiann/Fast-RUA-TRON2/tree/67b8b5ffa7c4a6dbe4f1d0c485ed43976e578ef0). Use a base pose sampled at exposure time. The [camera adapter](tron2_sim/observation.py) maps `head`, `left_wrist` and `right_wrist` to the three example mounts. Use `frame.in_base(T_world_base)` directly for an external camera. Both projection methods on the returned frame use `base_Link` coordinates and share the original image buffers.

```python
from tron2_sim.deployment import parallel_grip, pose_matrix, sdk_grasp_point

T_world_base = pose_matrix([*base_xyz, *base_wxyz])
head = observation.camera_in_base("head", T_world_base)
point_base_m = head.to_world((u, v))
grasp_base_m = sdk_grasp_point(left_ee_pose, offset_mm=30)
feedback = parallel_grip(sliders_m, requested_opening=0)
```

Apply the local −Z offset only to a controller FK pose (metres and WXYZ). Prompt `tron2` uses 30 mm and `v1` defaults to 42 mm. The parallel fixture has its own TCP and closes along local X, while the deployed gripper closes along local Y. Replan paths for the target tool. The 80 mm fixture reports normalized opening from 0 (closed) to 1 (open). Only a full-open request yields `holding=False`. Other requests leave it unknown. Tactile diagnostics, drives and rewards are unchanged.

## Supported scope

| Component | Support |
| --- | --- |
| Controller | Official V2.8.7 ARM64 dual-arm plugin |
| Simulator | MuJoCo and Isaac Sim with CPU PhysX ([tested versions](validation/upstream.json)) |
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

1. **Prepare the controller and model.** [prepare.py](runtime/prepare.py) verifies the archive and selected files, builds a boot image with the ARM64 controller and its dependencies, and extracts the DACH_TRON2A model for the host. Inside the guest, [the MROS configuration](runtime/mini.yaml) loads only the dual-arm plugin.
2. **Start the motor stream first.** The [launcher's](runtime/run_vm.sh) `Ready. Start the simulation client` message means the gateway is listening. The simulator sends the initial pose repeatedly on port 28477 and starts advancing physics when the first motor command arrives. [The guest](runtime/trial.sh) activates the plugin after at least 30 state frames and successful MROS negotiation. It marks the controller ready after more than 15 motor commands. Use `wait_ready(servo=True)` to also check the Servo publisher.
3. **Submit actions on a separate connection.** [The control server](runtime/control_server.py) accepts newline-delimited JSON on port 28479. It checks arm groups, array sizes and quaternion norms, and enforces URDF limits on joint targets. Keep the motor stream running during planning and while waiting for replies. Run `python -m tron2_sim --backend mujoco --serve` separately, or follow [the motion suite](examples/motion_suite.py) and issue requests in a worker thread while the main thread calls `SimulationLoop.tick()`.

| Benchmark action | Route inside the guest | What a successful reply means |
| --- | --- | --- |
| MoveJ for joint angles, MoveP for a Cartesian endpoint, MoveL for a straight path with optional blended waypoints | The plugin plans and executes a trajectory requested through `/arm/move/cmd`. | The controller accepted the request. Check feedback for completion. |
| ServoJ for joint targets, ServoP for Cartesian targets | The gateway publishes successive targets to `/arm/servo/cmd`. The plugin handles tracking and priority. | The gateway published one sample. Check feedback for tracking. |

Move takes priority over Servo. Wait for the previous Move to finish before streaming. The [motion API](#motion-interfaces) describes arm selection, target units and pose conventions.

### One pass through the motor loop

1. [MotorBridge](tron2_sim/client.py) sends a binary `STS1` frame with position (rad), velocity (rad/s), acceleration (rad/s²) and effort (N·m) for each channel. [NAMES](tron2_sim/protocol.py) fixes the order to seven left arm joints, seven right arm joints, head pitch and head yaw.
2. [The gateway](runtime/gateway.py) publishes the state on `/hil287/state` and immediately returns a `CMD2` frame with the latest `/hil287/cmd` and both end-effector positions. The plugin runs asynchronously, so consecutive replies can carry the same command. Each command contains desired angles `q_ref`, desired velocities `dq_ref`, feedforward torques `tau_ff` and gains `kp` and `kd`.
3. [SimulationLoop](tron2_sim/runner.py) holds those parameters between replies. At **each 1 ms physics step** it reads current angles `q` and velocities `dq`, recomputes the torque for each joint and clips it to the model's motor limits.

```text
tau = clip(tau_ff + kp * (q_ref - q) + kd * (dq_ref - dq), tau_min, tau_max)
```

If a load pushes the elbow away from a fixed target, the position and velocity errors change the next torque calculation. The engine integrates the motion, and the new state feeds back into step 1. In a custom scene, map joints by name and disable any additional position drives that would apply a second correction.

| Physics backend | How the engine applies torque and reports state |
| --- | --- |
| [MuJoCo](tron2_sim/backends/mujoco.py) | Loads the stock MJCF, writes torque to `ctrl`, steps with `mj_step` and reads `qacc` and `qfrc_actuator`. External disturbances enter separately via `qfrc_applied`. |
| [Isaac Sim](tron2_sim/backends/isaac.py) | Imports an MJCF derivative with a fixed stand for DACH or a floating robot and ground for DAM, removes target markers, disables self-collision and zeros drive gains. CPU PhysX receives motor effort plus disturbance via `set_joint_efforts`. The adapter estimates acceleration from successive velocities and reports the last commanded motor effort, excluding the disturbance. |

### Deciding when an action is complete

`get_joint_state()` reads the latest simulator state cached by the gateway. `get_ee_pose()` reads the plugin's forward kinematics (FK) from `/arm/ee_pose_state`, computed from joint feedback. These snapshots update independently. For the 2 cm move, track the distance to the goal, orientation error and perpendicular distance from the requested line. Choose tolerances and a settling window for your task. For example, [the motion suite](examples/motion_suite.py) requires position error below 12 mm for 0.4 simulated seconds, then checks final orientation, joint movement and cross-track error.

**Account for the different clocks.** The plugin and the host exchange loop both target 300 Hz. The loop advances at most 12 physics steps per exchange, so simulation time can lag wall time. During the v0.2.0 disturbance probes the host observed distinct motor commands at 98.82 Hz in MuJoCo and 37.59 Hz in Isaac Sim. The separate Servo tests published targets at about 40 Hz.

Once streaming, the bridge raises an error if a motor reply takes over 250 ms or the command receive counter stops advancing for over 250 ms. Each guest serves one motor connection at a time and exits on disconnect by default. The [VM pool](#simulation-time-servo-and-vm-pool) reuses guests and assigns each worker a separate pair of loopback ports.

### Seeing the feedback loop in a disturbance test

[The probe](tron2_sim/validation.py) applies +8 N·m only to the simulated left elbow from 0.25 to 0.55 simulated seconds while the reference angle stays fixed. The controller's reported left end-effector displacement peaked at 8.17 mm in [MuJoCo](validation/artifacts/v02-mujoco-probe/metrics.json) and 11.15 mm in [Isaac Sim](validation/artifacts/v02-isaac-probe/metrics.json). After the load was removed, median displacement over 0.80–0.97 s fell to 0.79 mm and 0.65 mm respectively. The [recorded traces](validation/README.md) let you compare the reference, actual joint angle and controller FK over time.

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

Omit `--probe` for MoveJ-only validation. Each run writes `trace.csv` and `metrics.json`. The guest writes `runtime/results/session-*/arm.log`; success requires both `pass_functional: true` and `LAB-END status=0`. The probe additionally requires `perturbation_test.passed: true`. Start a new guest for each standalone run.

For an external benchmark, use `--serve` to keep a built-in plant running for the guest session. To run the live regression for all five motion interfaces, start a fresh guest for each backend.

```bash
python -m examples.motion_suite --backend mujoco --out results/mujoco-motion.json
# For a fresh Isaac guest:
"$ISAAC_PYTHON" -m examples.motion_suite --backend isaac --out results/isaac-motion.json
```

## Mobile manipulator

Use `--model dam` for the [DAM_TRON2A](https://github.com/limxdynamics/tron2-robot-description/tree/6c01fc07eb0d004bc9c79a3466bb0542fbe0daf7/tron2a/DAM_TRON2A) with four independently steered wheels and a lift. The 16 arm and head channels still use the V2.8.7 Arm guest. A [host-side simulation controller](tron2_sim/mobile.py) computes the nine extra motor efforts from steering angle, wheel speed and lift feedback. Its gains and lift slew rate are simulation settings. The Ubuntu badges above cover DACH only.

### DAM with four-bar grippers

Prepare the OEM grippers and guest above. Pass [DAM](https://github.com/limxdynamics/tron2-robot-description/tree/0b68a827353edadec31fcbc06a6c731310654a45/tron2a/DAM_TRON2A) `xml/robot.xml` or the matching firmware file `runtime/build/DAM_TRON2A/xml/robot.xml` to `OEMRuntime(dam_xml=path)`. Keep the sibling meshes directory. Use `mirror=True` to swap the cubes. The DAM floating base, lift and chassis replace the DACH pedestal while retaining the arms, welded head, cameras and four-bar grippers. Mani-Sim drives nine mobile motors and the guest controls 14 arm joints.

`driver.drive(vx, vy, wz, lift, n)` accepts forward and left chassis velocities (m/s), yaw rate (rad/s) and a slide target (m, positive lowers the torso). It holds for n intervals of 40 ms then brakes for 0.8 s. In DAM traces the cube and `hand_world` use world coordinates. Ordinary hand feedback remains in `base_Link`. See the [Fast-RUA commands](https://github.com/zengxiong111/tron2-fast-rua/blob/main/README.md#dam-mobile-manipulator).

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

The [example](examples/mobile.py) checks forward travel, lateral travel, yaw, braking, lift travel and arm error. It records the final wheel speed and the highest absolute wheel speed sampled across all four wheels during the last 0.2 s of braking. The peak must stay below 0.1 rad/s. Compare `results/mobile.json` with the [MuJoCo and Isaac Sim results](validation/README.md#dam_tron2a-mobile-manipulation).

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

## Benchmark API

If the controller guest already runs on a separate terminal or computer, install the client into an existing benchmark environment:

```bash
python -m pip install "tron2-mani-sim @ git+https://github.com/zengxiong111/tron2-mani-sim.git@v0.2.0"
```

The repository checkout supplies the guest build and launcher. Use the `main` checkout and the [OEM setup](#reproduce-the-oem-four-bar-grippers) for the four-bar preview.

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

All Move calls return the official controller's service response. Keep exchanging state in parallel and use [measured feedback](#deciding-when-an-action-is-complete) to determine completion. The guest checks joint targets against official URDF limits and the controller applies its own constraints.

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

Cartesian poses use `[x,y,z,qw,qx,qy,qz]` in the `base_Link` frame with distances in metres and scalar-first quaternion order. Flatten dual-arm targets left then right. For a single arm use its seven values and the corresponding group. Consult the official [V2.8.7 SDK guide](https://www.limxdynamics.com/en/documents/856848486581276672).

```python
# Start from a reachable, settled pose. Keep the motor stream active during planning.
poses = controller.get_ee_pose()
left = poses[0].copy()
left[0] += 0.02
controller.move_l(left, duration=1.0, target_group=0)
```

To construct multiple MoveL waypoints, use `tron2_sim.motion.cartesian_waypoint` with exactly one positive timing field (`execution_duration`, `execution_speed`, or `execution_acc`), and the desired `blending_radius`. A single waypoint can also be requested with `move_l(left, target_group=0, speed=0.04)` or `move_l(left, target_group=0, acceleration=0.2)`. See [the motion suite](examples/motion_suite.py).

### Simulation-time Servo and VM pool

Run from the repository root after preparing the model and guest. For an older image, move `runtime/build/guest` to a backup directory and rebuild with `python runtime/prepare.py --part arm --firmware <archive>`. The pool starts QEMU itself. It inherits `USE_HVF=1` on Apple Silicon or `USE_KVM=1` on ARM64 Linux.

```python
from tron2_sim import VMPool
from tron2_sim.backends import create_plant

plant = create_plant("mujoco", model="dach")
try:
    with VMPool(size=1) as pool, pool.acquire(plant) as env:
        for i in range(3):
            state = env.reset() if i else plant.state()
            start = state.positions[:14].copy()
            goal = start.copy()
            goal[3] -= 0.08
            stats = env.run_servo("servo_j", start, goal, duration=2.0, hold=0.5)
            print(stats, plant.state().positions[3])
finally:
    plant.close()
```

**Timing.** `env.run_servo` drives the physics loop on the calling thread. A separate thread publishes at a wall-clock cadence (`rate=40` Hz by default). Ramp and hold duration follow completed simulation steps. Slow physics increases elapsed wall time. The wall timeout defaults to 60 seconds. ServoJ interpolates joint angles linearly. ServoP uses linear positions and shortest-arc quaternion SLERP. Flatten two poses to 14 values. Use `clock="wall"` or `python -m examples.motion_suite --backend mujoco --servo-clock wall` for comparison. Standalone loops can call `loop.run_servo(controller, ...)` directly. Move planning and the internal Arm update clock remain under firmware control.

**Isolation.** Acquisition starts a fresh episode. Each `env.reset()` disconnects the motor stream, replaces the guest MROS agent, official controller and gateway, and resets the caller's plant including mobile commands. The bridge holds physics at time zero until it receives fresh commands and FK, confirms Servo readiness and checks the initial reference. The return value is the initial `JointState`. Use the new `env.controller` and `env.loop` after each reset. The pooled gateway rejects expired sessions. Calling `plant.reset()` alone resets only the physics side.

**Concurrency.** Each worker needs a separate plant and an exclusive `with pool.acquire(plant, timeout=60) as env` lease. Finish all leases before closing the pool. While connected, keep calling `env.loop.tick()` and issue blocking Move requests in another thread. Idle guests need no feedback. The launcher's `HIL_VM_TIMEOUT` applies to the entire guest lifetime (default 1800 s). Set it appropriately for longer runs. The parallel example uses separate MuJoCo plants. Drive Isaac Sim on its own simulation thread. See the [live benchmark](examples/pool_benchmark.py) and [measurements](validation/README.md#simulation-time-servo-and-vm-pool).

### Measured actions and agent waits

Use the episode runtime for measured completion, cancellation and stale observation checks. Keep
the physics thread ticking while the agent reasons. A caller on a different thread can block in
`handle.result(timeout=...)`. A caller timeout leaves the motion running. The execution budgets
belong to `CompletionPolicy`.

```python
import numpy as np
from tron2_sim import JointTrajectory, ResetSpec, VMPool
from tron2_sim.backends import create_plant

plant = create_plant("mujoco")
try:
    q = np.zeros(14)
    q[[3, 10]] = [-0.15, -0.18]
    with VMPool() as pool, pool.acquire(plant, initial=ResetSpec(q, seed=42)) as env:
        rt = env.runtime
        frame = rt.snapshot()
        path = np.tile(frame.q[:14], (3, 1))
        path[:, [3, 10]] -= [[0, 0], [.02, .01], [.08, .06]]
        handle = rt.submit_trajectory(JointTrajectory(path, [0, .35, 1.5]), observed=frame)
        while not handle.done():
            env.loop.tick()
        print(handle.result().to_dict(), rt.health().to_dict())
finally:
    plant.close()
```

* Use `env.execute_trajectory(trajectory)` for a blocking standalone call with a `JointTrajectory`.
  `submit_move_j`, `submit_move_p` and `submit_move_l` take a target and keyword arguments
  `duration`, `target_group`, `policy` and `observed`. A single slot covers both arms. Concurrent
  submissions raise `BUSY`. Use only one command source in a session.
* `ResetSpec` takes 14 arm angles and optional two head angles. Only zero initial speeds are
  supported. The host owns task randomization and uses the seed. Invalid input is checked before
  teardown. After `env.reset(initial=...)`, fetch the new runtime, controller and loop. An older
  handle terminates with `reset`. Pass the input snapshot as `observed` to reject late decisions.
  Setting `max_observation_age_s` on acquire or attach makes the snapshot mandatory.
* `hold()` checks for an idle session. Keep driving the loop to maintain control.
  `inference_failed(exc)` gates new requests until `resume()` or reset. The world, gravity and
  contacts continue during inference. `pause_physics=True` raises `UnsupportedClockMode`.
* A measured `reached` result requires fresh samples within tolerance for 0.4 simulated seconds
  and controlled speeds below 0.03 rad/s. Defaults are 0.03 rad for joint targets, 0.002 rad for
  the MoveJ reference, and 12 mm plus 0.10 rad for each Cartesian arm. `get_joint_sample()` and
  `get_ee_sample()` expose independent counters and host receipt times. Only the benchmark can
  judge task success. A host can supply contact evidence via `report_blocked(action_id, reason)`.
  A timeout or obstruction on a stock Move requires reset. A confirmed ServoJ stop enters
  `retreat_required`. Submit a same-group path with a fresh post-stop observation,
  `retreat_from=result.action_id` and a path validator. Replan only after the retreat reaches
  its target. An unconfirmed stop requires reset. A controller fault ends the episode.
  Release its lease and acquire another. Never replay outstanding actions automatically.
* ServoJ uses one clock for both arms. Times start at zero and increase strictly. Supplying knot
  velocities enables cubic Hermite sampling. Position and available speed limits include interior
  extrema. The start must match within 0.02 rad. Pass `path_validator` for coupled wrist and
  collision checks, and `require_path_validator=True` to make it mandatory. A missed waypoint or
  excessive step can require retiming. `cancel(handle.action_id)` requests a measured hold for
  ServoJ. Wait for `cancelled` before replanning. Stock Move cancellation returns `UNSUPPORTED`.

### Embed in an existing simulator

```python
from tron2_sim import MuJoCoAdapter, VMPool

adapter = MuJoCoAdapter(model, data)  # initialized by the host
with VMPool() as pool, pool.attach(adapter) as session:
    session.begin_episode()           # activate at the current stationary pose
    while not host.done():
        session.before_step(sim_time_s=data.time)
        host.step_once()              # exactly one 1 ms host step
        frame = session.after_step(sim_time_s=data.time)
    session.end_episode()
```

Run `python -m examples.embedded_mujoco --fixed-head` or
`"$ISAAC_PYTHON" -m examples.embedded_isaac --fixed-head` for a DACH host with welded head joints.
Without the flag the example keeps both physical head channels. The Arm plugin does not stabilize the head.

The host owns pacing, grippers, task objects, resets and shutdown. The callbacks never step the
world. Set `name_map={protocol_name: host_name}` to rename joints. Keep the two grippers separate
from the 16 motor channels (left 7, right 7, head 2). Only a model missing **both** head joints
may opt into `fixed_head=(pitch, yaw)`. MuJoCo requires direct unit-gain torque motors. For Isaac
use `IsaacAdapter(articulation, dt=.001, limits=torque_pairs, joint_limits=position_pairs)` with
a metre-scale stage, a NumPy articulation and zero implicit gains on the controlled joints.
The host sets other efforts first. Kit 5.1 clears unselected efforts during indexed writes, so
the adapter merges the host's current values for that instance. This example uses one DACH instance per World.
For multiple instances and selective resets, see the [shared Isaac Lab trials](validation/isaac-lab-shared.zh-CN.md).

See the complete [MuJoCo](examples/embedded_mujoco.py) and [Isaac](examples/embedded_isaac.py)
hosts, [agent waits](examples/agent_wait.py), [trajectory and cancellation](examples/trajectory_servo_j.py),
[reset benchmark](examples/reset_benchmark.py) and [Ubuntu measurements](validation/parallel_ubuntu.md).

Run model inference on a separate thread. Refresh observations before submitting the next action,
exclude `controller_fault` from task reward statistics and use object state to score the task
separately from `MotionResult.reached`. The examples simulate inference delays with timers.
The [short trials](validation/parallel_ubuntu.md#recorded-runs) reached four MuJoCo workers and
two independent Isaac processes on the Ubuntu test machine. They do not establish a sustained
worker count, Fast-RUA or PyRUA training throughput, or grasp success.

### RGB capture without waiting on the physics thread

Create [MuJoCoCamera](tron2_sim/camera.py) on the physics thread before leasing a guest.
Its GL owner uses a private `MjData` and accepts one snapshot at a time. Keep the model read-only.
Set `process=True` to spawn a dedicated interpreter with its own model copy. Use a guarded main
entry point for that mode. It costs extra memory. The default uses a dedicated thread.
Keep `observed` with the returned image and discard earlier pairs at reset.

```python
from tron2_sim import MuJoCoCamera, VMPool

with MuJoCoCamera(plant.model) as rgb, VMPool() as pool, pool.acquire(plant) as env:
    observed = env.runtime.snapshot()
    image = rgb.try_capture(plant.data)
    while not image.done():
        env.loop.tick()
    pixels = image.result()
    # Pass pixels and observed to inference and keep the physics loop running.
```

A busy camera returns `None` on another capture request. In standalone mode a delayed exchange
can advance at most 12 physics steps. Excess wall time is counted in
`env.loop.discarded_wall_steps * plant.dt` and expires immediately. Only completed steps advance
the simulation clock. Embedded hosts still own their step schedule.

```bash
# Set USE_HVF=1 on Apple Silicon or MUJOCO_GL=egl for headless MuJoCo on Ubuntu.
python -m examples.parallel_benchmark --backend mujoco --matrix agent_wait --render --render-process --episodes-per-worker 5

# Short four-worker trial on one Ubuntu GPU
"$ISAAC_PYTHON" -m examples.parallel_benchmark --backend isaac --matrix scaling --workers 4 \
  --gpu-ids 0 --kit-startup serial --isaac-reset soft --warmup 0 --episodes-per-worker 2 --repeats 1
```

The Isaac benchmark initializes one Kit at a time by default and starts all guests together.
Its fixed-base DACH workers reset scene objects without restarting an active World. Use
`--kit-startup parallel` and `--isaac-reset hard` to test the alternatives. Standalone plants
still use a full reset by default. Two subsequent four-worker trials completed 16/16 control episodes.
See the [render and startup trials](validation/render_startup.md).

### Servo streaming

For a separate external client, this low-level example uses wall time. Use a persistent connection and confirm completion of any prior Move from measured state. Move has priority over Servo in the original plugin.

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

### Custom physics loop

For a custom benchmark scene, use the motor bridge directly. Supply the following data in `tron2_sim.NAMES` order in radians, rad/s, rad/s², and N·m. The [torque calculation](#one-pass-through-the-motor-loop) takes an array of 16 motor limit pairs and returns one torque per axis.

```python
from tron2_sim import MotorBridge

def run_scene(plant, should_stop, steps_due):
    # plant.state() returns a JointState. plant.limits has shape (16, 2).
    with MotorBridge() as bridge:
        while not should_stop():
            command = bridge.exchange(plant.state()).command
            if command is None:
                continue  # Send the initial pose again until the plugin responds.
            for _ in range(steps_due()):
                state = plant.state()
                tau = command.effort(state.positions, state.velocities, plant.limits)
                plant.step(tau, [0.0] * 16)  # 16 motor torques, no external load
```

The benchmark supplies `should_stop()` and a scheduler `steps_due()` that returns the number of physics steps to advance. For the built-in pacing and catch-up limit, use [SimulationLoop](tron2_sim/runner.py) directly. To select alternate host ports, set `HIL_STATE_PORT` and `HIL_CONTROL_PORT` when launching `runtime/run_vm.sh` and pass the corresponding ports to `MotorBridge` and `ControllerClient`.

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

## Weekly updates and Ubuntu tests

The badges show the firmware and simulator versions from the **last published Ubuntu test run**. Click the firmware badge for the [pinned files and SHA-256 hashes](runtime/manifest.json). Either simulator badge opens the [test record](validation/upstream.json), including the UTC timestamp, upstream revisions and maximum settled joint error for each simulator.

A private GitHub Actions workflow runs **every Monday at 00:23 UTC (08:23 Beijing time)**. The maintainer's computer can stay offline.

1. **Check upstream.** A GitHub-hosted job compares the [firmware release](https://www.limxdynamics.com/zh/documents/920624900388032512), package metadata, [SDK guide](https://www.limxdynamics.com/zh/documents/847884267345285120) and four LimX repositories against the published record. It tracks the [arm controller](https://github.com/limxdynamics/tron2_manipulation_controller), [DACH_TRON2A model](https://github.com/limxdynamics/tron2-robot-description), [MuJoCo simulator](https://github.com/limxdynamics/tron2_mujoco_sim) and [low-level SDK](https://github.com/limxdynamics/limxsdk-lowlevel). If nothing changed, the run ends here. The official firmware package supplies the controller and model.
2. **Test on Ubuntu.** A dedicated runner fetches the selected commit, verifies the firmware files and runs the offline tests. Each simulator gets two fresh QEMU guests, one for [10 motion and feedback checks](examples/motion_suite.py) and one for the [8 N·m elbow disturbance test](tron2_sim/validation.py). Both must produce passing metrics. An offline runner leaves the job queued.
3. **Publish together.** Once both simulators pass, a GitHub-hosted job commits the test record, all three badges and any compatible firmware changes together. If `main` has advanced, a checksum fails or a test fails, the published version and badges stay unchanged. The next weekly check retries outstanding updates. Incompatible changes require review.

Public pull requests run [offline CI](.github/workflows/ci.yml) on GitHub-hosted machines. Maintainers can also request a manual Ubuntu retest. Retesting unchanged inputs leaves the published record intact.

## Reproduction and limits

See [verified results](validation/README.md). The DACH Isaac adapter imports a fixed-base derivative of the official MJCF, strips the ground and target markers, and disables self-collision. MuJoCo loads the stock MJCF. Isaac uses the CPU PhysX backend; physics/geometry parity and a real-time 300 Hz loop are further work.

The validated motion services are the official Arm plugin's MoveJ, MoveP, MoveL, ServoJ and ServoP. The gateway uses the firmware's Move service (wire values 0, 3, 1 respectively) and structured Servo topic. Other subsystems, including head, chassis and end-effector tool calibration, require their own integration. The original controller reports a friction compensation fallback to gravity and payload compensation on the simulation serial.

The repository contains source code and checksum manifests. Official firmware, QEMU guest images, motor binaries, meshes and Isaac Sim are acquired locally. The adapter source is Apache-2.0; upstream assets and software are subject to their respective terms. See [LICENSE](LICENSE) and [NOTICE](NOTICE).
