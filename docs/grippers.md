# Four-bar grippers and RGB-D calibration

**English** · [简体中文](grippers.zh-CN.md) · [Project home](../README.md)

## Reproduce the OEM four-bar grippers

The [kinematic model](../tron2_sim/oem_gripper.py) follows the collision preview in [Fast-RUA-TRON2 at 67b8b5f](https://github.com/bcTiann/Fast-RUA-TRON2/tree/67b8b5ffa7c4a6dbe4f1d0c485ed43976e578ef0). It verifies the SHA-256 hashes of the manifest, `robot_grasper.xml` and all 40 STL files. Meshes are distributed separately. Skip the deployment checkout, mesh download and `TRON2_OEM_ROOT` setting if the complete model is already in `runtime/build/oem/DACH_TRON2A`.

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

The [example](../examples/oem_gripper.py) reports both arms' fingertips, grasp points and rigid mesh gaps at five openings. Use 30 mm for the six-chapter prompt or `--offset-mm 42` for v1. Rigid gaps range from about 7.79 to 78.04 mm. Encoder width and object retention require separate measurements.

This preview prescribes linkage poses without a VM, soft pads or grip forces. Use `load_oem_model(cameras=True, tabletop=True)` for three cameras and fixed blocks. The separate RoboDojo pickup fixture uses parallel sliders.

### Head and wrist cameras

To use the D405 meshes, run these commands from the repository root. If the matching robot description is already available, set only the two environment variables.

```bash
git clone https://github.com/limxdynamics/tron2-robot-description.git ../tron2-robot-description
git -C ../tron2-robot-description checkout 0b68a827353edadec31fcbc06a6c731310654a45
export DAM_XML="$PWD/../tron2-robot-description/tron2a/DAM_TRON2A/xml/robot.xml"
export TRON2_DACH_MESHES="$PWD/../tron2-robot-description/tron2a/DACH_TRON2A/meshes"
```

The [LimX grasper URDF](https://github.com/limxdynamics/tron2-robot-description/tree/0b68a827353edadec31fcbc06a6c731310654a45/tron2a/DACH_TRON2A) includes each D405 and its bracket in `wrist_roll_L_Link_cam.STL` and `wrist_roll_R_Link_cam.STL`. The [loader](../tron2_sim/oem_wrist.py) verifies the files and extracts just those components. It keeps the brackets in the factory wrist frames and aligns each housing to the measured optical mount. Colors and dark glass are illustrative. The [deployment collision boxes](https://github.com/bcTiann/Fast-RUA-TRON2/blob/67b8b5ffa7c4a6dbe4f1d0c485ed43976e578ef0/harness/src/rua_harness/real/tron2/self_collision.py#L121-L145) measure 42 × 42 × 23 mm for the housing and 104.5 × 45 × 14.1 mm for the bracket. They add no mass to the OEM wrist. No image rotation is applied.

Point `TRON2_DACH_MESHES` at the original `tron2a/DACH_TRON2A/meshes` directory or use `DAM_XML` from the same checkout. Without either camera STL in the automatic search paths, the visual model uses boxes. An incomplete or mismatched pair, or an invalid explicit directory, stops the build.

The three RGB-D views accept the [deployment calibration bundle](https://github.com/bcTiann/Fast-RUA-TRON2/blob/67b8b5ffa7c4a6dbe4f1d0c485ed43976e578ef0/harness/src/rua_harness/real/tron2/calibration.py). Set `TRON2_CAMERA_BUNDLE` to `calibration_bundle.json` and keep the original intrinsic and extrinsic JSON files beside it. Calibration data stays outside Git. After explicit selection, discovery checks the default path below and then `~/.local/share/tron2/active/sp_vision/data/final_calibration_20261209/calibration_bundle.json`. Missing automatic paths select nominal geometry. Invalid explicit paths fail. Set `TRON2_CAMERA_BUNDLE=nominal` for nominal 15° housings and approximate optics.

`head`, `left_wrist` and `right_wrist` follow the head pitch and two wrist roll links. Poses use exposure-time joints and calibration offsets. Rectified frames use color-camera intrinsics and optical Z depth in metres. Optical axes point right, down and forward. The simulated DAM shares DACH upper-body mounts and uses the moving `base_Link` transform. A different physical unit needs its own calibration.

```bash
export TRON2_CAMERA_BUNDLE="$HOME/tron2_camera_calibration/sp_vision/data/final_calibration_20261209/calibration_bundle.json"
python -c 'from tron2_sim.oem_gripper import load_oem_model; from tron2_sim.oem_camera import camera_profile; print(camera_profile(load_oem_model(cameras=True)))'
```

## Dynamic OEM grasping

The [dynamic scene](../tron2_sim/oem_dynamics.py) fixes the base and head, keeps the four-bar linkages and gives the red cube a free joint. [OEMRuntime](../tron2_sim/oem_runtime.py) runs the stock V2.8.7 Arm plugin inside QEMU. A physics thread applies arm efforts and gripper drive torques at 1 ms simulation steps, including during perception. Only the controller guest runs the arm firmware. Finger speed, torque limits and contact parameters are simulated.

Prepare the meshes above and follow the [Ubuntu setup](setup.md#ubuntu-quick-start) through `runtime/prepare.py`. The VM pool starts its own guest. On Apple Silicon set `export USE_HVF=1` before testing.

```bash
TRON2_RUN_OEM_VM=1 python -m unittest discover -s tests -p 'test_oem*.py' -v
```

For camera-guided pickup, the open-hand control and pick-and-place, follow the [Fast-RUA Harness instructions](https://github.com/zengxiong111/tron2-fast-rua/blob/main/docs/tron2/setup.md#controller-driven-pickup). `OEMRuntime.snapshot()` includes private object measurements for evaluation. Keep them out of policy inputs. The existing parallel-gripper benchmark is independent.

## Compare observations with deployment

The [read-only helpers](../tron2_sim/deployment.py) follow [Fast-RUA-TRON2 at 67b8b5f](https://github.com/bcTiann/Fast-RUA-TRON2/tree/67b8b5ffa7c4a6dbe4f1d0c485ed43976e578ef0). Use a base pose sampled at exposure time. The [camera adapter](../tron2_sim/observation.py) maps `head`, `left_wrist` and `right_wrist` to the three example mounts. Use `frame.in_base(T_world_base)` directly for an external camera. Both projection methods on the returned frame use `base_Link` coordinates and share the original image buffers.

```python
from tron2_sim.deployment import parallel_grip, pose_matrix, sdk_grasp_point

T_world_base = pose_matrix([*base_xyz, *base_wxyz])
head = observation.camera_in_base("head", T_world_base)
point_base_m = head.to_world((u, v))
grasp_base_m = sdk_grasp_point(left_ee_pose, offset_mm=30)
feedback = parallel_grip(sliders_m, requested_opening=0)
```

Apply the local −Z offset only to a controller FK pose (metres and WXYZ). Prompt `tron2` uses 30 mm and `v1` defaults to 42 mm. The parallel fixture has its own TCP and closes along local X, while the deployed gripper closes along local Y. Replan paths for the target tool. The 80 mm fixture reports normalized opening from 0 (closed) to 1 (open). Only a full-open request yields `holding=False`. Other requests leave it unknown. Tactile diagnostics, drives and rewards are unchanged.
