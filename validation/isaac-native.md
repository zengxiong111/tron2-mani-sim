# Live head and wrist RGB-D in Isaac Sim 5.1

**English** · [简体中文](isaac-native.zh-CN.md) · [DAM setup and scoring](isaac-full.md)

One Linux host can run both Kit processes and the policy client. The [physics process](../examples/isaac_full.py) owns the floating DAM, free workpiece and V2.8.7 Arm guest. The [RTX worker](../examples/isaac_rgbd.py) owns a separate paused stage. At each capture, the [bridge](../examples/native_bridge.py) reads one live state from `isaac.sock`, computes the camera poses and sends the measured transforms to `vision.sock`. All requested cameras share the same `step_id`. Physics continues during rendering and inference.

## 1. Prepare one private scene directory

Start at the repository root. Prepare the [Ubuntu guest](../docs/setup.md#ubuntu-quick-start) with `runtime/prepare.py --model both` and the [OEM grasper meshes](../docs/grippers.md#reproduce-the-oem-four-bar-grippers). Keep `qemu-system-aarch64` on the physics process's PATH. Use a regular Python environment for export. Choose a fresh directory for each episode as the physics server opens `trace.jsonl` for writing.

```bash
export SIM="$PWD"
export RUN="$SIM/results/live"
export DAM_XML="$SIM/runtime/build/DAM_TRON2A/xml/robot.xml"
export TRON2_CAMERA_BUNDLE=nominal
python -m pip install -e '.[mujoco]' usd-core scipy pillow
mkdir -p "$SIM/results"
mkdir -m 700 "$RUN"
cp "$DAM_XML" "$RUN/dam.xml"
cp examples/native_bridge.py "$RUN/"
python -m examples.export_isaac_oem --dam-xml "$DAM_XML" --out "$RUN/robot.usdc"
python -m examples.isaac_shuffle "$RUN" --seed 27
python - <<'PY'
import json, os
from pathlib import Path
from tron2_sim.oem_camera import camera_profile
from tron2_sim.oem_gripper import load_oem_model

profile = camera_profile(load_oem_model(cameras=True))
Path(os.environ["RUN"], "camera_profile.json").write_text(json.dumps(profile))
print(profile["source"], list(profile["cameras"]))
PY
python -m unittest discover -s tests -p test_isaac_rgbd.py -v
```

For the original wrist meshes, set `TRON2_DACH_MESHES` to the [LimX DACH mesh folder](https://github.com/limxdynamics/tron2-robot-description/tree/0b68a827353edadec31fcbc06a6c731310654a45/tron2a/DACH_TRON2A/meshes) before export. Use the same DAM, mesh directory and calibration on the Fast-RUA host. Re-export `robot.usdc` and `camera_profile.json` together after changing calibration. The wrist housings and brackets are included in the USD, so the Isaac host needs no extra STL files.

For a measured profile, replace `nominal` above with the absolute path to your private `calibration_bundle.json` before export. Verify `deployment_bundle` in the output. The nominal profile prints `simulation_defaults` and uses the factory 15° mount with approximate intrinsics. Keep the profile and its source files private. The tests cover projection, encoding, exposure checks, private fields and camera FK. They skip optional checks when their dependencies are absent.

[Scene generation](../examples/isaac_shuffle.py) translates the tabletop and legs together, keeping the cabinet and 500 g part fixed at their initial locations. Reuse the seed for comparisons or omit it to sample a new table position. Generate the assets once before either process starts. Restart both for a new layout.

## 2. Run two Kit processes on the same host

Set `ISAAC_PYTHON` to the absolute path of a Python executable with Isaac Sim 5.1, SciPy and Pillow. Start **two terminals** at the repository root and run this block in both. GPU 0 is an example. Both processes can use the same GPU if there is enough memory.

```bash
export SIM="$PWD"
export RUN="$SIM/results/live"
export TRON2_ISAAC_GPU=0
export TRON2_RUNTIME="$SIM/runtime"
export PYTHONPATH="$SIM${PYTHONPATH:+:$PYTHONPATH}"
cd "$RUN"
```

In **terminal A**, start the camera worker and wait for `RTX RGB-D ready`.

```bash
"$ISAAC_PYTHON" -u "$SIM/examples/isaac_rgbd.py" --gpu "$TRON2_ISAAC_GPU"
```

In **terminal B**, start CPU PhysX and wait for `READY`. The default sockets `vision.sock` and `isaac.sock` must be in the same working directory as the bridge. The pool starts its own controller guest.

```bash
"$ISAAC_PYTHON" -u "$SIM/examples/isaac_full.py"
```

Each physics step is 1 ms in simulation time. The server applies measured-feedback arm commands, chassis and finger efforts, then advances PhysX with rendering disabled. It writes one private evaluation sample every 40 steps. Slow controller or rendering work can increase wall time. `TRON2_IDLE_S` defaults to 240 seconds without new commands. Set it before starting physics if inference may take longer. The camera worker reconstructs each measured pose with USD joint frames and uses zero timeline advance. It never reads the trace or writes to the physics stage.

## 3. Capture from the client

In a **third terminal**, use regular Python with NumPy and SciPy, starting at the repository root. The following smoke test only prints sizes and the exposure step.

```bash
cd results/live
python - <<'PY'
import json, subprocess, sys

request = {"op": "capture", "names": ["head", "left_wrist", "right_wrist"]}
raw = subprocess.check_output(
    [sys.executable, "-u", "native_bridge.py"],
    input=(json.dumps(request) + "\n").encode(),
)
reply = json.loads(raw)
if "error" in reply:
    raise RuntimeError(reply["error"])
assert not {"puck", "score", "contacts", "pad_forces_n"} & reply.keys()
assert set(reply["frames"]) == set(request["names"])
for name, frame in reply["frames"].items():
    assert frame["rgb"] and frame["depth"]
    print(reply["step_id"], name, frame["w"], frame["h"])
PY
```

For a persistent client, run `python -u native_bridge.py` in the scene directory and exchange one JSON line per request and reply. A remote client can run the same command over `ssh -T` in that directory. Keep the sockets on the simulator host. A capture can request any nonempty subset of the three names. The bridge also accepts `state`, `drive`, `move`, `gripper` and `wait` as documented in the [command table](isaac-full.md#start-one-episode).

Each frame contains base64 JPEG `rgb`, base64 grayscale PNG `depth` (unsigned 16-bit millimetres, zero invalid), size `w,h`, rectified intrinsics `K` and world-from-camera `T`. OpenCV axes point right, down and forward. Depth is RTX `distance_to_image_plane`, the optical Z coordinate. Centered overscan and nearest-pixel sampling account for unequal focal lengths and off-center principal points. The head clips below 60 mm to clear the CAD cover, wrists below 5 mm, and all cameras beyond 10 m.

**Keep evaluation data private.** Only trusted host processes should have access to raw sockets, assets, calibration, logs and traces. The worker needs the part transform to draw the scene. Give the policy only the bridge observations. The bridge excludes the part pose, target-specific forces and contacts, and the verdict. Net jaw loads measure all contacts and cannot identify the object. Keep the generator seed and table location out of policy inputs.

At the end of the episode, stop physics from the trusted host in the scene directory. Then press Ctrl+C in terminal A.

```bash
python -c 'from native_bridge import exchange; print(exchange("isaac.sock", {"op": "stop"}))'
```

## Offline optical center check

Keep the measured trace.jsonl in its original scene directory. Run from the checkout with the export environment. At 40 ms intervals this reports minimum signed distances from each optical center to three rails, two stiles and three hinges. Negative values indicate penetration. Positive values cannot rule out housing contacts, other robot collisions or impacts between samples.

```bash
python -m examples.isaac_optical_clearance "$RUN/trace.jsonl" --profile "$RUN/camera_profile.json" --cabinet "$RUN/cabinet.usdc" --dam-xml "$DAM_XML" > "$RUN/optical.json"
```

## Cabinet transfer results

### Visual grounding and feedback control

[All six live runs](artifacts/dam-isaac/single-task-visual.json) include a direct motor control and five high-level trials. [Fast-RUA](https://github.com/zengxiong111/tron2-fast-rua/blob/main/docs/tron2/visual-grounding.md) sees only the initial three images and one sentence. It returns a pixel, named destination and plan. The controller computes grasp, base movement and release conditions from subsequent RGB-D and proprioception. The final run lifted the 500 g part 35.3 mm and released it onto the table, where it settled for 1.145 s. Only one table layout was tested end to end.

After the trial, put the matching `trace.jsonl` and `cabinet.usdc` beside `events.json` and `frames/`. Run the following from the repository root. This offline audit scores model clicks separately from visual estimates using USD ray intersections and depth agreement within 2 mm. It interpolates the recorded part poses between 40 ms trace samples.

```bash
python validation/isaac_visual_audit.py results/grounded \
  --cabinet results/grounded/cabinet.usdc --out results/grounded/visual-audit.json
```

### One instruction with Fast-RUA

With the two LimX D405 housings and brackets installed, the [500 g rerun](artifacts/dam-isaac/single-task-d405.json) ended with **0 mm lift**. Both cameras cleared their housings at all 15 exposures. Of the [14 model decisions](https://github.com/zengxiong111/tron2-fast-rua/blob/main/docs/tron2/single-task-d405.json), 12 changed or repeated a gripper setting. Two pixel commands pointed to a cabinet rail and the back panel. Motion checks rejected both. The model issued no base command.

[Three earlier trials](artifacts/dam-isaac/single-task.json) used the same open cabinet, 500 g workpiece, table and calibrated cameras as the earlier transfer. **None reached a grasp.** The model issued no base motion. The part rose 0 mm in every trial. See the [single-instruction client and input controls](https://github.com/zengxiong111/tron2-fast-rua/blob/main/docs/tron2/single-task.md) and [model replies](https://github.com/zengxiong111/tron2-fast-rua/blob/main/docs/tron2/single-task-run.json).

The [physics evaluator](isaac-full.md#interpret-the-score) times each hand's two pad contacts independently. Either hand can extract the part. The bridge withholds contact identity, part poses and scores from the policy.

### Earlier transfer with geometric guidance

The mobile TRON2 used its left gripper to take a **500 g metal part** from an open cabinet and place it on a side table sampled at scene generation. Mani-Sim runs the official V2.8.7 dual-arm controller and closes the feedback loops for the wheels, lift and fingers. Isaac Sim 5.1 advances the floating robot and free workpiece in PhysX at 1 ms intervals.

1. Follow the [live RGB-D guide](#1-prepare-one-private-scene-directory) to export the scene and start the physics and RTX camera processes. Select the deployment calibration bundle to match the trial. Omit `--seed` to sample a new table position.
2. Start [Fast-RUA's native cabinet client](https://github.com/zengxiong111/tron2-fast-rua/blob/main/docs/tron2/native-cabinet.md). The head and both wrists share one exposure step. The bridge keeps simulator object poses, table coordinates and scores private.
3. Check `score.success` in `trace.jsonl` against the [placement criteria](isaac-full.md). The part must clear the cabinet while held, leave both fingers and settle within the table boundary for at least 0.5 s.

The [fourth trial](artifacts/dam-isaac/native-cabinet.json) reached **36.2 mm** of lift and finished with **66.3 mm** of clearance to the nearest table edge after **1.108 s** of stable placement. The first three development attempts did not complete the task. All four used one sampled layout, a fixed head and a sliding-finger approximation. The minimum left wrist optical center clearance to the guard was 101.8 mm at 40 ms sampling intervals. This check excludes the housing and motion between samples.
