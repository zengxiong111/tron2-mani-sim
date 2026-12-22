# TRON2 scaling control benchmark

Run `20261222T071129.573353Z` on Ubuntu 24.04.5 LTS x86_64 using tcg.

The batch rate includes guest lifetime and warmup. Steady time spans the first measured lease through the final measured release. Aborted or missing batches suppress rates.

| Backend | Workers | Guest | Clock | Delay ms | Valid | Warmup valid | Batch / h | Steady / h | Efficiency |
|---|---:|---|---|---:|---:|---:|---:|---:|---:|
| isaac | 4 | reuse | sim | 0 | 8/8 | 0/0 | 627.020 | 826.184 | — |

Kit startup order was **serial**. Worker and all-ready times are outside the episode rates.

GPUs [0]. Maximum tested **4**, maximum qualified **—**, provisional worker count **—**. No complete qualifying scaling series. Inspect errors, skips and sample counts.

P99 estimates from fewer than 100 samples are limited. The table includes maxima.
Additional distributions and host metrics are in `summary.json`.

## 4 workers, reuse, sim, 0 ms delay

1/1 completed batches, 4 boots, 0 restarts. Errors `{}`.


| Metric | n | P50 | P95 | P99 | Max |
|---|---:|---:|---:|---:|---:|
| lease_wait_s | 8 | 7.77701e-06 | 1.4432e-05 | 1.49704e-05 | 1.5105e-05 |
| boot_s | 4 | 10.7067 | 10.7068 | 10.7069 | 10.7069 |
| setup_s | 8 | 7.72366 | 8.18791 | 8.23129 | 8.24214 |
| episode_s | 8 | 17.1525 | 17.698 | 17.7514 | 17.7648 |
| wall_s | 8 | 8.54331 | 8.72693 | 8.75947 | 8.7676 |
| sim_s | 8 | 2.52 | 2.5278 | 2.53116 | 2.532 |
| rtf | 8 | 0.295674 | 0.315946 | 0.31717 | 0.317476 |
| command_hz | 8 | 163.788 | 169.286 | 169.429 | 169.465 |
| publish_hz | 8 | 37.483 | 38.187 | 38.266 | 38.2858 |
| missed_slots | 8 | 21.5 | 28.6 | 29.72 | 30 |
| interval_p95_ms | 8 | 49.0277 | 50.0108 | 50.0139 | 50.0147 |
| interval_p99_ms | 8 | 51.5166 | 52.0375 | 52.0992 | 52.1146 |
| reply_p99_ms | 8 | 29.5094 | 31.9414 | 32.0919 | 32.1295 |
| max_tracking_error_rad | 8 | 0.00385247 | 0.0042042 | 0.00428894 | 0.00431012 |
| final_error_rad | 8 | 4.28462e-05 | 5.09184e-05 | 5.23925e-05 | 5.2761e-05 |
| half_sim_s | 8 | 1.092 | 1.092 | 1.092 | 1.092 |
| hold_drift_rad | 8 | 3.44955e-06 | 3.45293e-06 | 3.45307e-06 | 3.4531e-06 |
| worker_startup_s | 4 | 6.32561 | 6.40701 | 6.41254 | 6.41392 |
| all_ready_s | 1 | 25.2769 | 25.2769 | 25.2769 | 25.2769 |
| first_setup_s | 4 | 7.72366 | 8.04284 | 8.07832 | 8.08719 |
| reset_s | 4 | 7.26748 | 8.21819 | 8.23735 | 8.24214 |
