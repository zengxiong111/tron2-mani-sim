# TRON2 scaling control benchmark

Run `20261222T070408.290400Z` on Ubuntu 24.04.5 LTS x86_64 using tcg.

The batch rate includes guest lifetime and warmup. Steady time spans the first measured lease through the final measured release. Aborted or missing batches suppress rates.

| Backend | Workers | Guest | Clock | Delay ms | Valid | Warmup valid | Batch / h | Steady / h | Efficiency |
|---|---:|---|---|---:|---:|---:|---:|---:|---:|
| isaac | 4 | reuse | sim | 0 | 6/7 | 0/0 | — | — | — |

Kit startup order was **serial**. Worker and all-ready times are outside the episode rates.

GPUs [0]. Maximum tested **4**, maximum qualified **—**, provisional worker count **—**. No complete qualifying scaling series. Inspect errors, skips and sample counts.

P99 estimates from fewer than 100 samples are limited. The table includes maxima.
Additional distributions and host metrics are in `summary.json`.

## 4 workers, reuse, sim, 0 ms delay

0/1 completed batches, 3 boots, 0 restarts. Errors `{'worker_lost': 1}`.

- b0000 aborted — worker exited unexpectedly | incomplete batch

| Metric | n | P50 | P95 | P99 | Max |
|---|---:|---:|---:|---:|---:|
| lease_wait_s | 6 | 1.03745e-05 | 1.56705e-05 | 1.58405e-05 | 1.5883e-05 |
| boot_s | 3 | 12.3341 | 12.8757 | 12.9238 | 12.9358 |
| setup_s | 6 | 8.02391 | 8.38092 | 8.40453 | 8.41044 |
| episode_s | 7 | 17.4816 | 102.948 | 132.025 | 139.294 |
| wall_s | 6 | 8.65746 | 8.8347 | 8.83821 | 8.83909 |
| sim_s | 6 | 2.52 | 2.52 | 2.52 | 2.52 |
| rtf | 6 | 0.291098 | 0.299619 | 0.299729 | 0.299757 |
| command_hz | 6 | 158.408 | 167.493 | 168.88 | 169.227 |
| publish_hz | 6 | 37.2512 | 37.5333 | 37.5729 | 37.5828 |
| missed_slots | 6 | 23 | 33.25 | 33.85 | 34 |
| interval_p95_ms | 6 | 48.8059 | 50.0168 | 50.0419 | 50.0482 |
| interval_p99_ms | 6 | 51.324 | 51.6805 | 51.7542 | 51.7726 |
| reply_p99_ms | 6 | 29.4124 | 32.0629 | 32.1071 | 32.1182 |
| max_tracking_error_rad | 6 | 0.00372312 | 0.00381075 | 0.00382319 | 0.0038263 |
| final_error_rad | 6 | 4.76619e-05 | 5.35393e-05 | 5.4254e-05 | 5.44326e-05 |
| half_sim_s | 6 | 1.092 | 1.092 | 1.092 | 1.092 |
| hold_drift_rad | 6 | 3.43753e-06 | 3.44346e-06 | 3.44394e-06 | 3.44406e-06 |
| worker_startup_s | 4 | 6.43654 | 9.98905 | 10.4766 | 10.5985 |
| all_ready_s | 1 | 29.8022 | 29.8022 | 29.8022 | 29.8022 |
| first_setup_s | 3 | 8.29237 | 8.39863 | 8.40808 | 8.41044 |
| reset_s | 3 | 6.84976 | 7.86796 | 7.95846 | 7.98109 |
