# TRON2 scaling control benchmark

Run `20261222T070211.398970Z` on Ubuntu 24.04.5 LTS x86_64 using tcg.

The batch rate includes guest lifetime and warmup. Steady time spans the first measured lease through the final measured release. Aborted or missing batches suppress rates.

| Backend | Workers | Guest | Clock | Delay ms | Valid | Warmup valid | Batch / h | Steady / h | Efficiency |
|---|---:|---|---|---:|---:|---:|---:|---:|---:|
| isaac | 3 | reuse | sim | 0 | 6/6 | 0/0 | 494.448 | 653.469 | — |

Kit startup order was **parallel**. Worker and all-ready times are outside the episode rates.

GPUs [0]. Maximum tested **3**, maximum qualified **—**, provisional worker count **—**. No complete qualifying scaling series. Inspect errors, skips and sample counts.

P99 estimates from fewer than 100 samples are limited. The table includes maxima.
Additional distributions and host metrics are in `summary.json`.

## 3 workers, reuse, sim, 0 ms delay

1/1 completed batches, 3 boots, 0 restarts. Errors `{}`.


| Metric | n | P50 | P95 | P99 | Max |
|---|---:|---:|---:|---:|---:|
| lease_wait_s | 6 | 1.92655e-05 | 4.13023e-05 | 4.17589e-05 | 4.1873e-05 |
| boot_s | 3 | 10.315 | 10.315 | 10.315 | 10.315 |
| setup_s | 6 | 7.55898 | 7.66914 | 7.68209 | 7.68533 |
| episode_s | 6 | 16.3167 | 16.597 | 16.627 | 16.6345 |
| wall_s | 6 | 7.83042 | 8.18325 | 8.23452 | 8.24733 |
| sim_s | 6 | 2.52 | 2.529 | 2.5314 | 2.532 |
| rtf | 6 | 0.322588 | 0.324842 | 0.325306 | 0.325422 |
| command_hz | 6 | 181.04 | 187.051 | 187.759 | 187.937 |
| publish_hz | 6 | 37.9627 | 38.6803 | 38.7092 | 38.7165 |
| missed_slots | 6 | 16 | 20 | 20 | 20 |
| interval_p95_ms | 6 | 38.4288 | 49.4995 | 49.5815 | 49.6021 |
| interval_p99_ms | 6 | 51.0138 | 51.5211 | 51.5964 | 51.6153 |
| reply_p99_ms | 6 | 25.6092 | 28.1771 | 28.6143 | 28.7236 |
| max_tracking_error_rad | 6 | 0.00382951 | 0.00387728 | 0.0038825 | 0.0038838 |
| final_error_rad | 6 | 4.01969e-05 | 5.4417e-05 | 5.55306e-05 | 5.58089e-05 |
| half_sim_s | 6 | 1.092 | 1.092 | 1.092 | 1.092 |
| hold_drift_rad | 6 | 3.44114e-06 | 3.45212e-06 | 3.45435e-06 | 3.4549e-06 |
| worker_startup_s | 3 | 7.99083 | 7.99653 | 7.99703 | 7.99716 |
| all_ready_s | 1 | 7.99716 | 7.99716 | 7.99716 | 7.99716 |
| first_setup_s | 3 | 7.62056 | 7.67886 | 7.68404 | 7.68533 |
| reset_s | 3 | 7.54053 | 7.57374 | 7.57669 | 7.57743 |
