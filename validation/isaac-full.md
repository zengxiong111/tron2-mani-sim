# Isaac Sim 5.1 · DAM cabinet pickup

**English** · [简体中文](isaac-full.zh-CN.md) · [Project setup](../README.md)

The [server](../examples/isaac_full.py) loads a floating DAM robot and a free 500 g stepped workpiece. Isaac Sim runs CPU PhysX at 1 ms per step. A QEMU guest runs the official V2.8.7 Arm controller. The host applies its arm commands and controls the lift, four steering joints, four wheels and four finger slides. The head stays at pitch 0.78 rad and yaw 0. After reset, the server applies joint efforts and PhysX resolves the contacts.

## Export and check the scene offline

Prepare the [OEM meshes](../docs/grippers.md#reproduce-the-oem-four-bar-grippers) and [DAM model](../docs/setup.md#mobile-manipulator) first. For a new controller image and both robot models, follow the [Ubuntu setup](../docs/setup.md#ubuntu-quick-start) with `runtime/prepare.py --model both` and the firmware archive. Use a regular Python environment for export. These commands run from the repository root without starting Isaac Sim or QEMU.

```bash
python -m pip install -e '.[mujoco]' usd-core
export TRON2_CAMERA_BUNDLE=nominal
export RUN="$PWD/results/isaac-full"
export DAM_XML="$PWD/runtime/build/DAM_TRON2A/xml/robot.xml"
mkdir -p "$RUN"
cp "$DAM_XML" "$RUN/dam.xml"
python -m examples.export_isaac_oem --dam-xml "$DAM_XML" --out "$RUN/robot.usdc"
python - <<'PY'
import os
from pathlib import Path
from examples.cabinet_usd import export
from tron2_sim.cabinet import Cabinet

export(Path(os.environ["RUN"]), Cabinet(mass=0.5, friction=0.25))
PY
python -m unittest discover -s tests -p test_isaac_oem.py -v
```

The default `Cabinet()` produces a 260 g part. The server checks for 500 g. The [offline tests](../tests/test_isaac_oem.py) re-export both assets to a temporary directory and check the composed USD, joint frames, initial posture, jaw gaps and independent part. Missing assets or dependencies cause skips. Passing these tests does not establish a successful grasp.

The [exporter](../tron2_sim/backends/isaac_oem.py) builds 28 rigid bodies and 27 joints under `/World/Robot` when referenced. The floating root is `base_Link`. Each hand uses two independent slides with OEM jaw meshes and convex hull collision. Positive travel opens the fingers, with 35.128 mm per slide and a rigid gap of 7.788–78.043 mm. The crank links stay in the open pose. Across 101 equally spaced commands, the slide model differs from the MuJoCo four-bar mechanism by up to 4.68 mm along the wrist axis and 0.67 mm in gap. Cabinet dimensions are estimates from a photo. The grip settings and friction are simulation parameters.

## Start one episode

On the Isaac host, set `ISAAC_ROOT` to the Isaac Sim 5.1 installation directory. Run from the repository root with the prepared guest, DACH model and QEMU available. The working directory must contain `robot.usdc`, `cabinet.usdc` and `dam.xml`. Use a fresh directory to preserve previous traces. The pool starts its own guest. The GPU index selects the headless app's active GPU.

```bash
export SIM="$PWD"
export TRON2_RUNTIME="$SIM/runtime"
export PYTHONPATH="$SIM${PYTHONPATH:+:$PYTHONPATH}"
export TRON2_ISAAC_GPU=0
cd "$SIM/results/isaac-full"
"$ISAAC_ROOT/python.sh" "$SIM/examples/isaac_full.py"
```

After `READY`, use a second terminal in the same working directory. Each Unix socket connection carries one newline-terminated JSON request and reply. The example reads a snapshot and leaves the server running. Send `{"op":"stop"}` to finish. The socket defaults to `isaac.sock` and can be set with `TRON2_ISAAC_SOCKET`.

```bash
python - <<'PY'
import json, os, socket

with socket.socket(socket.AF_UNIX) as client:
    client.connect(os.environ.get("TRON2_ISAAC_SOCKET", "isaac.sock"))
    client.sendall(b'{"op":"state"}\n')
    print(json.loads(client.makefile("rb").readline()))
PY
```

| `op` | Inputs and effect |
| --- | --- |
| `drive` | Chassis-frame `vx`, `vy` in m/s and `wz` in rad/s, each bounded by ±0.3. `lift` in [0, 0.611] m increases downward. Drive for `n` × 40 ms (1–100), then command zero velocity for 800 ms. |
| `move` | `q` has 14 radians per row, left arm then right. `times` starts at zero with at least two strictly increasing timestamps in seconds. The runtime checks the wrist path and waits for completion. |
| `gripper` | Use a separate command with `arm` set to `left` or `right`, `opening` from 0 (closed) to 1 (open), and `speed` and `force` in (0, 100]. Advances 480 ms. Check actual `openings` for progress. |
| `wait` | Advance `n` × 40 ms (1–200). |
| `state`, `stop` | Read current feedback or end the episode. |

## Interpret the score

The simulation advances between requests. The server records `trace.jsonl` every 40 physics steps, while the contact counter updates every step. Read `score.success` at the snapshot of interest. For extraction, all three conditions must hold together.

- Both pads of **one hand** must each exert more than 0.01 N on the part for at least 500 consecutive steps. Left and right timers in `hold_s_by_arm` are independent. Breaking either contact resets only that hand’s timer.
- The part's current centre is more than 20 mm above its initial height.
- The entire part clears the cabinet front by more than 10 mm along world X, using `0.340 − centre_x − 0.034` metres.

Without a side table, holding the part clear of the cabinet is sufficient. Keep part poses, contact forces and scores private to the evaluator. This server exposes simulator state and does not stream RGB-D frames.

## Side table and color RTX recording

Export with `Cabinet(mass=0.5, friction=0.25, side_table=True)` and run the Fast-RUA client with `--angled`. The table is 380 × 550 mm at shelf height. After extraction, every hand in `extracted_by` must be commanded open and both of its fingers must open beyond 33 mm. All four pads must lose contact with the part. These and the placement criteria below must hold for 500 consecutive 1 ms steps. The center must be on the table inset by one puck radius, within 1.5 mm of the expected height, with linear speed below 5 mm/s and angular speed below 0.1 rad/s. The server reports `extracted` and `settled_s` separately.

The export includes illustrative white, graphite and blue finishes, rubber wheels and the D455 housing. Its mass is already included in the fixed head. For external MuJoCo views enable `MjvOption.geomgroup[3]` to show the cover that the head sensor itself omits.

After the trial, from the scene directory, run `"$ISAAC_ROOT/python.sh" "$SIM/examples/isaac_replay.py" --out isaac.mp4 --stride 2 --fps 25` for a 2× recording. The recording uses measured link coordinates and the free part pose in a paused RTX scene. Use the live server for physics and scoring. The recorder requires Pillow, SciPy and imageio-ffmpeg in the Isaac environment.
