# TRON2 scaling control benchmark

Run `20261222T070907.393300Z` on Ubuntu 24.04.5 LTS x86_64 using tcg.

The batch rate includes guest lifetime and warmup. Steady time spans the first measured lease through the final measured release. Aborted or missing batches suppress rates.

| Backend | Workers | Guest | Clock | Delay ms | Valid | Warmup valid | Batch / h | Steady / h | Efficiency |
|---|---:|---|---|---:|---:|---:|---:|---:|---:|
| isaac | 4 | reuse | sim | 0 | 8/8 | 0/0 | 620.334 | 822.077 | — |

Kit startup order was **serial**. Worker and all-ready times are outside the episode rates.

GPUs [0]. Maximum tested **4**, maximum qualified **—**, provisional worker count **—**. No complete qualifying scaling series. Inspect errors, skips and sample counts.

P99 estimates from fewer than 100 samples are limited. The table includes maxima.
Additional distributions and host metrics are in `summary.json`.

## 4 workers, reuse, sim, 0 ms delay

1/1 completed batches, 4 boots, 0 restarts. Errors `{}`.


| Metric | n | P50 | P95 | P99 | Max |
|---|---:|---:|---:|---:|---:|
| lease_wait_s | 8 | 1.7987e-05 | 6.11816e-05 | 7.16379e-05 | 7.4252e-05 |
| boot_s | 4 | 10.8118 | 11.096 | 11.1213 | 11.1276 |
| setup_s | 8 | 7.81777 | 8.20772 | 8.24901 | 8.25934 |
| episode_s | 8 | 17.415 | 17.752 | 17.7889 | 17.7982 |
| wall_s | 8 | 8.50866 | 8.74151 | 8.743 | 8.74338 |
| sim_s | 8 | 2.52 | 2.5278 | 2.53116 | 2.532 |
| rtf | 8 | 0.296181 | 0.299075 | 0.299086 | 0.299088 |
| command_hz | 8 | 154.53 | 160.8 | 162.014 | 162.317 |
| publish_hz | 8 | 36.8366 | 37.9675 | 38.0666 | 38.0914 |
| missed_slots | 8 | 27 | 34.2 | 36.44 | 37 |
| interval_p95_ms | 8 | 49.8083 | 50.2868 | 50.4013 | 50.43 |
| interval_p99_ms | 8 | 51.3161 | 51.8377 | 51.8452 | 51.8471 |
| reply_p99_ms | 8 | 27.9214 | 33.6613 | 34.8739 | 35.1771 |
| max_tracking_error_rad | 8 | 0.00383395 | 0.00391176 | 0.00393099 | 0.00393579 |
| final_error_rad | 8 | 4.47703e-05 | 5.1069e-05 | 5.20616e-05 | 5.23098e-05 |
| half_sim_s | 8 | 1.092 | 1.0998 | 1.10316 | 1.104 |
| hold_drift_rad | 8 | 3.44689e-06 | 3.4531e-06 | 3.45314e-06 | 3.45314e-06 |
| worker_startup_s | 4 | 6.30786 | 12.3747 | 13.2266 | 13.4396 |
| all_ready_s | 1 | 32.196 | 32.196 | 32.196 | 32.196 |
| first_setup_s | 4 | 7.9161 | 8.21406 | 8.25028 | 8.25934 |
| reset_s | 4 | 7.74494 | 8.0592 | 8.10133 | 8.11186 |
