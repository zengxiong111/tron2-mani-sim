# TRON2 scaling control benchmark

Run `20261222T070106.219346Z` on Ubuntu 24.04.5 LTS x86_64 using tcg.

The batch rate includes guest lifetime and warmup. Steady time spans the first measured lease through the final measured release. Aborted or missing batches suppress rates.

| Backend | Workers | Guest | Clock | Delay ms | Valid | Warmup valid | Batch / h | Steady / h | Efficiency |
|---|---:|---|---|---:|---:|---:|---:|---:|---:|
| isaac | 3 | reuse | sim | 0 | 6/6 | 0/0 | 503.897 | 671.124 | — |

Kit startup order was **serial**. Worker and all-ready times are outside the episode rates.

GPUs [0]. Maximum tested **3**, maximum qualified **—**, provisional worker count **—**. No complete qualifying scaling series. Inspect errors, skips and sample counts.

P99 estimates from fewer than 100 samples are limited. The table includes maxima.
Additional distributions and host metrics are in `summary.json`.

## 3 workers, reuse, sim, 0 ms delay

1/1 completed batches, 3 boots, 0 restarts. Errors `{}`.


| Metric | n | P50 | P95 | P99 | Max |
|---|---:|---:|---:|---:|---:|
| lease_wait_s | 6 | 7.84401e-06 | 1.2652e-05 | 1.26864e-05 | 1.2695e-05 |
| boot_s | 3 | 10.315 | 10.3152 | 10.3152 | 10.3152 |
| setup_s | 6 | 7.02147 | 7.66411 | 7.67912 | 7.68287 |
| episode_s | 6 | 15.6934 | 16.1467 | 16.1539 | 16.1557 |
| wall_s | 6 | 7.60418 | 7.88244 | 7.91877 | 7.92786 |
| sim_s | 6 | 2.52 | 2.529 | 2.5314 | 2.532 |
| rtf | 6 | 0.332188 | 0.343446 | 0.345959 | 0.346588 |
| command_hz | 6 | 177.618 | 192.312 | 194.392 | 194.912 |
| publish_hz | 6 | 38.4237 | 38.5896 | 38.6018 | 38.6049 |
| missed_slots | 6 | 12 | 14.25 | 14.85 | 15 |
| interval_p95_ms | 6 | 27.9368 | 28.2196 | 28.2722 | 28.2853 |
| interval_p99_ms | 6 | 51.1597 | 51.7812 | 51.8912 | 51.9187 |
| reply_p99_ms | 6 | 25.9844 | 29.6311 | 29.6911 | 29.7061 |
| max_tracking_error_rad | 6 | 0.00394201 | 0.00406412 | 0.00406542 | 0.00406575 |
| final_error_rad | 6 | 4.6005e-05 | 5.65149e-05 | 5.77668e-05 | 5.80798e-05 |
| half_sim_s | 6 | 1.092 | 1.101 | 1.1034 | 1.104 |
| hold_drift_rad | 6 | 3.4376e-06 | 3.45145e-06 | 3.45192e-06 | 3.45203e-06 |
| worker_startup_s | 3 | 6.37263 | 6.3901 | 6.39166 | 6.39205 |
| all_ready_s | 1 | 19.0967 | 19.0967 | 19.0967 | 19.0967 |
| first_setup_s | 3 | 6.50699 | 7.56528 | 7.65935 | 7.68287 |
| reset_s | 3 | 7.53545 | 7.60059 | 7.60638 | 7.60782 |
