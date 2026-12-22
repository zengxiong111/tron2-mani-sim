# Render jitter and Isaac worker startup

December 22, 2026. Tests used the official V2.8.7 Arm guest with fixed-base DACH_TRON2A, a 1 ms physics step and the [previously recorded hosts](parallel_ubuntu.md#recorded-runs). The Apple M1 used MuJoCo 3.3.7 and QEMU HVF. Ubuntu used an RTX 5080, CPU PhysX in Isaac Sim 5.1 or MuJoCo 3.3.7 with EGL, and QEMU TCG. These are short control tests on shared machines. They do not establish a sustained capacity, a grasp rate or a guarantee against scheduling delays.

## What changed

* MuJoCo snapshots integration state on the physics thread. The GL owner updates geometry on a private `MjData`. Capture has one outstanding request. The 10 Hz benchmark skips a slot if that request is still busy. It checks the image shape, counts finished frames and continues exchanging motor feedback until the last readback completes. The time to observe completion includes polling. Isaac camera calls stay on the Kit thread.
* After a long stall the standalone loop still completes up to 12 physical steps on the next exchange. Excess wall time expires. Subsequent ticks no longer accelerate to repay accumulated delay. `discarded_wall_ms` measures this lost wall-clock pacing budget. Simulation time and action progress advance only on actual steps. The controller still faults on replies over 250 ms. The waypoint guard is unchanged.
* Isaac workers start in order by default. Each must finish initializing the plant and optional camera before the next Kit starts. A barrier keeps all guest launches and measured episodes parallel. The parent records startup durations and exit codes, limits each initialization separately and checks known ports even on failure. A pipe to the launcher also closes when a worker dies. This lets the launcher terminate its own guest. The lost-owner test verified exit and port release with HVF and TCG.
* The dedicated DACH benchmark initializes the physics view with a full World reset, then uses scene resets on a running World. Each lease still resets positions, velocities, gains, effort, plant time and the official controller session. The underlying Kit timeline can continue across episodes. Standalone callers retain hard resets by default. The soft path is excluded for the mobile base. Host-owned Worlds keep their own reset policy.

## MuJoCo timing

The [short probes](artifacts/latency-20261222/mac/probes.json) compare the controller at `5e84390` against the new pacing and dedicated render thread. The same Python wrapper sampled the completion time of each tick in a 0.8 s wait, followed by a two-second dual-arm trajectory. Each cell contains five independent controller sessions. The reported gap is the median across the five per-session maximum tick intervals. The 50 ms case sleeps after each actual RGB readback to simulate a slow camera.

| Condition | Original gap | New gap | Frames before → after | Motions before → after |
|---|---:|---:|---:|---:|
| 320 × 240 RGB | 85.02 ms | 8.93 ms | 30 → 37 | 5/5 → 5/5 |
| RGB plus 50 ms | 113.42 ms | 16.04 ms | 24 → 30 | 5/5 → 5/5 |

In a separate test, the physics thread slept for 161 ms at about 0.725 simulated seconds into the move. At most 108 simulated milliseconds elapsed inside a 25 ms wall interval before the change, compared with 31 ms afterward. One [old trace](artifacts/latency-20261222/mac/before-hvf-stall/b0000-w0-e3.csv) missed a waypoint and the guard rejected the motion. The changed loop reached the goal in 5/5 trials. These injected stalls reproduce the failure mode. The source of the original host pause remains unknown.

### Longer waits

| Backend and capture owner | Wait lengths (s) | Reached | Completed frames | Worst recorded wait tick gap |
|---|---|---:|---:|---:|
| [M1, GL thread](artifacts/latency-20261222/mac/hvf-async-waits/report.md) | 0.1, 2, 5, 15, 30 twice | 9/10 | 994 | 259.0 ms |
| [M1, GL process](artifacts/latency-20261222/mac/hvf-process-waits/report.md) | 0.1, 2, 5, 15, 30 twice | 10/10 | 1,032 | 124.3 ms |
| [Ubuntu, EGL thread](artifacts/latency-20261222/ubuntu/egl-async-waits/report.md) | 0.1, 2, 5, 15, 30 | 5/5 | 521 | 37.7 ms |
| [Ubuntu, Isaac Kit](artifacts/latency-20261222/ubuntu/isaac-rgb-waits/report.md) | 0.1, 2, 5 | 3/3 | 71 | 42.8 ms |

The last M1 thread trial had a [267.08 ms controller reply](artifacts/latency-20261222/mac/hvf-async-waits/episodes.jsonl). The failed exchange was outside the gap statistic at that revision. The current logger also counts the failing tick. The process run isolated the interpreter at the cost of copying the model and transferring frames. Its first 0.1 s wait lasted 0.220 s while the image finished. Host load varied, so the results cannot isolate the cause of the timeout. These measurements are below the 100-wait qualification sample. The Mac measurements preceded the final change from full forward dynamics to position-only visualization. Pixel tests with both GL owners and the Ubuntu EGL run used the position-only path.

## Isaac on one RTX 5080

Each worker has its own Kit, World and guest. The tests used two attempted ramps per worker, no warmup, no camera and one batch per row. Rates include QEMU start and stop. The separate all-ready column includes Kit startup, model load and the wait for the last worker. The early [three-process baseline](artifacts/latency-20261222/ubuntu/kit3-original/report.md) completed 6/6, with at least 30 seconds of RTX pipeline compilation waits observed in a Kit log.

| Workers | Initialization | World reset | All ready | Valid / started | Valid episodes/h |
|---:|---|---|---:|---:|---:|
| [3](artifacts/latency-20261222/ubuntu/kit3-serial/report.md) | Sequential | Hard | 19.10 s | 6/6 | 503.9 |
| [3](artifacts/latency-20261222/ubuntu/kit3-parallel/report.md) | Simultaneous | Hard | 8.00 s | 6/6 | 494.4 |
| [4](artifacts/latency-20261222/ubuntu/kit4-serial/report.md) | Sequential | Hard | 29.80 s | 6/7 | Aborted |
| [4](artifacts/latency-20261222/ubuntu/kit4-soft/report.md) | Sequential | Soft | 32.20 s | 8/8 | 620.3 |
| [4, repeat](artifacts/latency-20261222/ubuntu/kit4-repeat/report.md) | Sequential | Soft | 25.28 s | 8/8 | 627.0 |

The simultaneous three-worker trial followed the sequential trial with warm caches. It initialized faster in this sample. Sequential startup limits concurrent setup work and makes a stuck worker identifiable. It does not guarantee faster initialization. In the four-worker hard reset trial, all four Kits became ready. One worker then stopped making progress during activation. Its Kit log ended in the timeline reset path. The isolated guest and worker were stopped manually after over two minutes. Six ordinary attempts passed, the interrupted seventh is preserved as `worker_lost` and the eighth never started.

Both subsequent four-worker batches reused the active physics view and completed all 16 attempts. The second batch also used the owner pipe. The final process check found no remaining test workers or TCP listeners on the 100 ports recorded across the Ubuntu tests. The observed stall has not been proven to have a single driver-level cause. Four workers remain a tested short-run configuration. The full qualification samples, camera load at four workers and two-hour soak are still outstanding.

## Reproduce

Use a prepared checkout. The [probe](render_probe.py) temporarily instruments a single benchmark worker, adds the requested sleep and records the time between completed ticks. The code under test is selected by `PYTHONPATH` and printed at startup. Each invocation needs a new output directory.

```bash
# Apple Silicon
export USE_HVF=1
baseline=$(mktemp -d)
git archive 5e84390 examples tron2_sim | tar -xf - -C "$baseline"
PYTHONPATH="$baseline" python validation/render_probe.py --stall-ms 161 --out results/previous-stall
PYTHONPATH="$PWD" python validation/render_probe.py --stall-ms 161 --out results/current-stall
PYTHONPATH="$PWD" python validation/render_probe.py --readback-ms 50 --out results/current-delay
python -m examples.parallel_benchmark --backend mujoco --matrix agent_wait --workers 1 \
  --render --render-process --episodes-per-worker 10
TRON2_LIVE=1 python -m unittest discover -s tests -v

# Ubuntu x86-64
unset USE_HVF USE_KVM
MUJOCO_GL=egl python -m examples.parallel_benchmark --backend mujoco --matrix agent_wait \
  --render --workers 1 --episodes-per-worker 5
"$ISAAC_PYTHON" -m examples.parallel_benchmark --backend isaac --matrix scaling --gpu-ids 0 \
  --workers 4 --kit-startup serial --isaac-reset soft --startup-timeout-s 80 \
  --warmup 0 --episodes-per-worker 2 --repeats 1 --ram-per-worker-mib 7168 --vram-per-worker-mib 3072
```

For the three-worker comparison, set `--workers 3 --isaac-reset hard` and vary `--kit-startup`. For a synchronous control use `--inline-render` in place of `--render-process` on MuJoCo. Omit both flags for a dedicated thread. Older archived manifests without `isaac_reset` used hard reset. The [raw runs](artifacts/latency-20261222/) were collected during development on top of `5e84390`. The Ubuntu machine ran a file copy without Git metadata. Absolute script paths were removed. The standalone short probes retain individual gap statistics and the rejected motion trace. Each regular benchmark directory includes the inputs needed by `python -m examples.benchmark_report --input DIR`.
