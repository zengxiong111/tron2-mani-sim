# Parallel control on Ubuntu x86-64

This benchmark measures a DACH_TRON2A simulation with the V2.8.7 Arm guest. Model inference and grasp evaluation are outside the workload. Keep [Apple Silicon HVF results](README.md#simulation-time-servo-and-vm-pool) separate. Use the scaling, soak and fault experiments to assess server capacity.

## Reproduce

Prepare the guest and model following the [Ubuntu quick start](../docs/setup.md#ubuntu-quick-start). Run from the checkout root in the Python environment of the simulator. Check the standalone motion suite first. Each benchmark invocation creates its own guests. No external VM should be listening on its behalf.

```bash
unset USE_HVF USE_KVM
export HIL_VM_TIMEOUT=10800

python -m examples.parallel_benchmark --backend mujoco --matrix timing --keep-traces
python -m examples.parallel_benchmark --backend mujoco --matrix lifecycle --workers 1 2
python -m examples.parallel_benchmark --backend mujoco --matrix scaling --workers 1 2 4 8 16 32 \
  --warmup 2 --episodes-per-worker 10 --repeats 3 --out results/parallel/mj
python -m examples.benchmark_report --input results/parallel/mj --output results/parallel/mj/report.md

"$ISAAC_PYTHON" -m examples.parallel_benchmark --backend isaac --matrix scaling \
  --workers 1 2 4 --gpu-ids 0 --out results/parallel/isaac
```

Each MuJoCo worker owns its plant in one thread. Each Isaac worker starts a separate Python process with a single Kit, CPU PhysX and one requested RTX GPU. GPU IDs are distributed round-robin. Check the Kit log against the GPU mapping in `batches.jsonl`. Kit startup is serialized by default. Each ready worker waits for its peers before creating a guest. `--kit-startup parallel` launches all Kits together. `--startup-timeout-s` limits each initialization. Per-worker and all-ready times are logged separately. The fixed-base Isaac benchmark defaults to `--isaac-reset soft` after the initial full World reset. Use `--isaac-reset hard` to repeat the original stop/play cycle. Each worker flushes measurements before closing Kit. A missed worker verdict or a shutdown exceeding `--shutdown-timeout-s` (30 seconds by default) aborts that batch. Shared-world throughput is outside this experiment.

| Matrix | Workload | Default sample |
|---|---|---|
| `timing` | Single worker, 0.3 s initial hold, 2 s dual-elbow ServoJ ramp, 0.5 s final hold. Both clocks with 0 or 20 ms added exchange delay | 3 trials per combination |
| `lifecycle` | Same ramp without delay. Cross fresh and reused guests with both interpolation clocks, rotating the order | 3 independent batches per cell, at least 6 attempts each |
| `scaling` | Reused guests with simulation interpolation | Per worker, 2 warmups and 10 measured attempts, 3 batches |
| `agent_wait` | Live feedback for 0.1, 2, 5, 15 or 30 wall seconds followed by a five-knot dual-arm move in the same session | At least 100 waits per worker count in complete cycles |
| `soak` | Repeat the short ramp at one candidate size. Finish the last started episode | 2 hours |
| `fault` | Disconnect worker zero. Recover on a new lease, reject an old observation, complete another ramp while peers keep stepping | 2 workers, 2 attempts each, including 1 deliberate disconnect |

Repeat timing and lifecycle tests under the Isaac interpreter using `--backend isaac --gpu-ids 0`. Validate each candidate at the same worker count and hardware configuration. The following commands use one worker for illustration. Use a distinct empty output directory for each invocation, or omit `--out` for a timestamped directory.

```bash
python -m examples.parallel_benchmark --backend mujoco --matrix agent_wait --workers 1 --seed 42
MUJOCO_GL=egl python -m examples.parallel_benchmark --backend mujoco --matrix agent_wait --workers 1 --seed 42 --render
python -m examples.parallel_benchmark --backend mujoco --matrix soak --workers 1 --duration-s 7200
python -m examples.parallel_benchmark --backend mujoco --matrix fault --workers 2
HIL_VM_TIMEOUT=45 python -m examples.parallel_benchmark --backend mujoco --matrix soak \
  --duration-s 65 --min-remaining-s 20 --workers 1
```

The seed labels attempts for comparison. The scene and wait sequence are fixed. `--render` requests 320 × 240 RGB readbacks up to 10 times per wall second during the wait. MuJoCo uses a single pending snapshot and a dedicated GL thread by default. Select `--render-process` for a separate interpreter or `--inline-render` for a synchronous comparison. Waits continue ticking while an outstanding image finishes. The final frame can extend the measured wait. Isaac stays on its owner thread and uses a dedicated [camera sensor](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/sensors/isaacsim_sensors_camera.html). Render calls add real latency. The benchmark keeps the original stream watchdogs enabled.

Each guest is configured for 2 vCPUs and 1200 MiB. Before each batch the runner checks available memory against configurable budgets of 1500 MiB per MuJoCo worker (2200 MiB for process rendering), 6000 MiB per Isaac worker and 2048 MiB VRAM per Isaac worker. These are preflight estimates. Inspect the single-worker `resources.csv` before expanding. Adjust `--ram-per-worker-mib` and `--vram-per-worker-mib` for the host. First check that a guest can finish one attempt in the remaining lifetime. The pool rotates guests **between** leases when the margin falls below `--min-remaining-s`, default 120. A failed warmup, repeated worker failures, resource failure or aborted batch stops expansion and records skipped cells.

## Read the results

* `manifest.json` lists the planned cells, host, package versions, acceleration, commit, dirty flag and launch arguments. `resources.csv` samples host CPU on Linux, process tree RSS, available memory and NVIDIA device counters about once per second. Unavailable fields are blank.
* `episodes.jsonl` preserves launched attempts with separate warmup, failure and injection labels. `traces/` retains available failure traces. Use `--keep-traces` for all traces. An initialization failure may have no trajectory. `batches.jsonl` includes activation and shutdown boundaries, worker status, guest counts and omissions. Boot failures before the first lease are batch errors.
* `summary.json` and `report.md` can be regenerated from the raw files with `examples.benchmark_report`. Compare the timing medians for `half_sim_s`. The measured fraction counts all started, non-warmup attempts. Each successful ramp must meet the final 14-axis error limit of less than 0.005 rad.
* Total throughput is 3600 times valid measured attempts divided by concurrent batch seconds, including guest startup, warmup and shutdown. Model import and renderer warmup are excluded. Steady throughput uses the first measured checkout through the last measured release. Both rates are suppressed for incomplete batches. P99 values with fewer than 100 samples are exploratory.
* Scaling efficiency is throughput divided by worker count and by matching single-worker throughput. A candidate needs at least three complete batches with two warmups and ten measured episodes per worker, successful warmups and ≥99% valid measurements. Choose the smallest qualifying count within 95% of the highest measured qualifying rate. Require the soak and fault checks and inspect process cleanup before adopting it. The intentional fault is scored separately. A missing candidate means there is insufficient qualifying evidence.

## Recorded runs

The [subsequent camera and multi-Kit tests](render_startup.md) include four-worker runs, changes to reset behavior and a retained failed batch. The original measurements below predate these changes.

### December 22, 2026 · Scope

These are engineering trials on a shared desktop. **There is no qualified capacity recommendation yet.** We exercised up to four MuJoCo workers and two independent Isaac processes on one GPU. Some runs overlapped other simulation work. The firmware remained V2.8.7. Tests used the working tree based on `dfb6622` during development. Ubuntu ran from a file copy without Git metadata, so empty SHA fields and the corresponding dirty flags do not identify a clean checkout. The [records](artifacts/runtime-20261222/) omit absolute checkout paths. The CUDA toolkit version was unavailable.

| Host | Controller guest | Physics |
|---|---|---|
| Ubuntu 24.04.5 x86-64, i5-14600KF, 20 logical CPUs, 46.9 GiB RAM, one RTX 5080, driver 580.196.07 | QEMU 8.2.2 TCG | MuJoCo 3.3.7 or Isaac Sim 5.1.0 with CPU PhysX |
| macOS arm64, Apple Silicon | QEMU 11.1.4 HVF | MuJoCo 3.3.7 |

### Ubuntu timing and throughput

[One timing trial per cell](artifacts/runtime-20261222/ubuntu/parallel/mujoco-timing/report.md) measured when the left elbow first crossed half of the commanded displacement. The added delay was 20 ms per exchange. The change from the zero-delay run was −321 ms for wall interpolation (0.917 → 0.596 simulated seconds) and −95 ms for simulation interpolation (1.222 → 1.127). Baseline real-time factors differed, so the reduction is exploratory. The measurement excludes model execution, contacts and handover events.

[Single-worker MuJoCo lifecycle](artifacts/runtime-20261222/ubuntu/parallel/mujoco-lifecycle/report.md) used two episodes per condition, all eight valid. With wall interpolation, fresh and pooled guests achieved 162.0 and 212.2 valid episodes/hour. With simulation interpolation the corresponding rates were 135.0 and 196.1. Each fresh cell booted twice. Each pooled cell booted once. For comparison, the [separate Apple Silicon experiment](artifacts/runtime-20261222/mac/parallel/lifecycle-local/report.md) completed all 24 attempts across one and two workers.

The scaling trials used a single batch per configuration, two episodes per worker, no warmup, no camera and no additional latency. The rates include guest startup and teardown. RTF is the per-episode median. These small samples cannot establish tail latency or sustained throughput. The linked reports include sample counts, P50, P95, P99 and maxima.

| Backend | Workers | Valid | Valid episodes/h | Efficiency | RTF | Worst final error (rad) |
|---|---:|---:|---:|---:|---:|---:|
| [MuJoCo](artifacts/runtime-20261222/ubuntu/parallel/mujoco-scaling/report.md) | 1 | 2/2 | 230.0 | 100% | 0.993 | 0.0002661 |
| MuJoCo | 2 | 4/4 | 451.3 | 98% | 0.999 | 0.0003145 |
| MuJoCo | 4 | 8/8 | 863.6 | 94% | 0.796 | 0.0004873 |
| [Isaac](artifacts/runtime-20261222/ubuntu/parallel/isaac-scaling-r3/report.md) | 1 | 2/2 | 218.3 | 100% | 0.541 | 0.0000428 |
| Isaac | 2 | 4/4 | 371.1 | 85% | 0.375 | 0.0000506 |

Two earlier Isaac attempts are retained. In the [first](artifacts/runtime-20261222/ubuntu/parallel/isaac-scaling/report.md), shutdown hung after two episodes and the worker was stopped. In the [second](artifacts/runtime-20261222/ubuntu/parallel/isaac-scaling-r2/report.md), concurrent importers used the same temporary USD paths and the two-worker cell aborted during initialization. The successful rerun used private mesh directories and flushed worker results before Kit fast shutdown.

### Host integration and recovery

* The Ubuntu standalone suites passed 10/10 each on [MuJoCo](artifacts/runtime-20261222/ubuntu/mujoco-motion.json) and [Isaac](artifacts/runtime-20261222/ubuntu/isaac-motion.json) as an initial compatibility check. These runs preceded the last runtime edits.
* The [MuJoCo](artifacts/runtime-20261222/ubuntu/embedded-mj/result.json) and [Isaac](artifacts/runtime-20261222/ubuntu/embedded-isaac-r4/result.json) host-owned scenes completed left and synchronized dual moves. A mid-trajectory reset invalidated the old observation. The new pose accepted a new move. Both hosts retained finger commands and a marker and continued another 100 steps after release. The inactive arm drifted at most 0.001902 and 0.000015 rad respectively. During about five wall seconds, simulated time advanced 0.942 and 0.555 s with 1,273 and 1,229 new commands. Live feedback does not guarantee real-time physics.
* The welded head variants passed on [MuJoCo HVF](artifacts/runtime-20261222/mac/embedded-fixed/result.json) and [Isaac TCG](artifacts/runtime-20261222/ubuntu/embedded-isaac-fixed/result.json). Each adapter mapped 14 actual joints, supplied two fixed head values and preserved the host's two independent finger controls. Isaac emitted importer warnings, including USD material and path warnings. These checks cover control and stepping only.
* The [Isaac disconnect test](artifacts/runtime-20261222/ubuntu/parallel/isaac-fault/episodes.jsonl) closed the motor connection of one of two independent Kits. The peer received 5,932 further commands. The recovered worker rejected a stale observation, and all three ordinary attempts passed. Across the Ubuntu parallel runs the final check found no test workers in the run directory and no TCP listeners on the 56 recorded ports.
* [MuJoCo fault injection](artifacts/runtime-20261222/ubuntu/parallel/mujoco-fault/episodes.jsonl) closed worker zero's motor connection. The peer counter increased by 3,956, the new lease rejected the stale observation and all three ordinary attempts passed. The deliberate disconnect is recorded separately. The [short guest lifetime check](artifacts/runtime-20261222/mac/parallel/rotate-local/report.md) on Apple Silicon used a 17 s guest lifetime and 9 s minimum margin. Four attempts completed with two guest boots.
* On Apple Silicon, [18 holds](artifacts/runtime-20261222/mac/check-wait/episodes.jsonl) covering 0.1, 1, 2, 5, 15 and 30 seconds followed by motion all passed. Worst hold drift was 0.000280 rad. [Thirty trajectories](artifacts/runtime-20261222/mac/check-trajectory/episodes.jsonl) covered both arms individually and together, ten trials each. A separate cancellation settled in 0.518 s and reverse replanning succeeded. Across reached moves, the maximum endpoint error was 0.000709 rad. CSVs in this trajectory directory retain the first sample per 100 ms of simulation and the last sample. Rerunning the example records every tick.
* With actual MuJoCo RGB readback on Apple Silicon, the [first batch](artifacts/runtime-20261222/mac/parallel/mj-render-local/report.md) passed 4/5. The first trajectory had a 161 ms sampling gap after the wait, missed a waypoint and returned `RETIME_REQUIRED`. No cause was isolated. An [unchanged repeat](artifacts/runtime-20261222/mac/parallel/mj-render-repeat/report.md) passed 5/5. Combined, 9/10 passed. This does not meet the 99% target.

### Alternating initial poses

Each cycle used default → A → B → default. The following statistics include the first checkout in each run. The Isaac totals combine four separate Kit sessions of 32, 32, 16 and 20 attempts, in two concurrent pairs. Two additional attempts to start a third simultaneous Kit stalled before any reset and were stopped. These startup failures are outside the episode denominator. One Kit logged asynchronous shader compilation waits. A continuous 100-reset Isaac session remains unverified.

| Backend and raw data | Valid | P50 s | P95 s | P99 s | Max s |
|---|---:|---:|---:|---:|---:|
| [MuJoCo HVF](artifacts/runtime-20261222/mac/check-reset/episodes.jsonl) | 100/100 | 2.595 | 2.654 | 2.818 | 3.000 |
| Isaac TCG [1](artifacts/runtime-20261222/ubuntu/reset-isaac-1/episodes.jsonl), [2](artifacts/runtime-20261222/ubuntu/reset-isaac-2/episodes.jsonl), [4](artifacts/runtime-20261222/ubuntu/reset-isaac-4/episodes.jsonl), [5](artifacts/runtime-20261222/ubuntu/reset-isaac-5/episodes.jsonl) | 100/100 | 7.572 | 8.347 | 8.498 | 8.735 |

All activations returned at step zero. Both measured initial pose and first arm reference errors were below 1e−8 rad.

### Remaining checks

Repeat timing, lifecycle and scaling with the full sample sizes above on a host with controlled load. First address startup contention and inspect the camera-related workload for long gaps. Run the camera-on and camera-off wait matrices and the two-hour soak separately for each qualifying backend. There is no evidence yet for shared-World Isaac operation beyond offline tests, 8–32 workers, sustained stability or training success. The DAM mobile regression ran in the local test suite. The standalone online DAM and disturbance campaigns were not repeated in this series.

The raw parallel logs are grouped by host and run. The reports were regenerated using the current reader, which keeps fresh and rotated guest starts out of warm reset timings. Earlier records sometimes repeated the same guest's boot duration on subsequent checkouts. The reader counts identical boot durations on the same worker and ports only once per batch. To verify a report without modifying these records, copy the run directory first.

```bash
trial=$(mktemp -d)
cp -R validation/artifacts/runtime-20261222/ubuntu/parallel/mujoco-scaling "$trial/run"
python -m examples.benchmark_report --input "$trial/run"
diff -u validation/artifacts/runtime-20261222/ubuntu/parallel/mujoco-scaling/summary.json "$trial/run/summary.json"
```
