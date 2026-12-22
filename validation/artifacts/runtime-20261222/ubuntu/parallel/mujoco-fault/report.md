# TRON2 fault control benchmark

Run `20261222T055949.709090Z` on Ubuntu 24.04.5 LTS x86_64 using tcg.

The batch rate includes guest lifetime and warmup. Steady time spans the first measured lease through the final measured release. Aborted or missing batches suppress rates.

| Backend | Workers | Guest | Clock | Delay ms | Valid | Warmup valid | Batch / h | Steady / h | Efficiency |
|---|---:|---|---|---:|---:|---:|---:|---:|---:|
| mujoco | 2 | reuse | sim | 0 | 3/4 | 0/0 | 198.305 | 258.637 | — |

P99 estimates from fewer than 100 samples are limited. The table includes maxima.
Additional distributions and host metrics are in `summary.json`.

## 2 workers, reuse, sim, 0 ms delay

1/1 completed batches, 3 boots, 1 restarts. Errors `{'injected_disconnect': 1}`.


| Metric | n | P50 | P95 | P99 | Max |
|---|---:|---:|---:|---:|---:|
| lease_wait_s | 4 | 4.41101e-06 | 5.53631e-06 | 5.54087e-06 | 5.54201e-06 |
| boot_s | 3 | 12.3381 | 12.3392 | 12.3393 | 12.3393 |
| setup_s | 4 | 7.50887 | 17.3101 | 18.6813 | 19.0241 |
| episode_s | 4 | 17.0652 | 29.3486 | 30.2638 | 30.4926 |
| wall_s | 3 | 3.53262 | 3.87975 | 3.9106 | 3.91831 |
| sim_s | 3 | 2.526 | 2.5314 | 2.53188 | 2.532 |
| rtf | 3 | 0.713351 | 0.750751 | 0.754076 | 0.754907 |
| command_hz | 3 | 155.043 | 159.122 | 159.484 | 159.575 |
| publish_hz | 3 | 36.3918 | 37.3418 | 37.4262 | 37.4473 |
| missed_slots | 3 | 12 | 16.5 | 16.9 | 17 |
| interval_p95_ms | 3 | 50.0053 | 50.0068 | 50.0069 | 50.007 |
| interval_p99_ms | 3 | 50.1636 | 72.4713 | 74.4542 | 74.9499 |
| reply_p99_ms | 3 | 51.2956 | 56.6668 | 57.1442 | 57.2636 |
| max_tracking_error_rad | 3 | 0.0090274 | 0.00949338 | 0.0095348 | 0.00954515 |
| final_error_rad | 3 | 0.000250258 | 0.000361366 | 0.000371242 | 0.000373711 |
| half_sim_s | 3 | 1.188 | 1.2204 | 1.22328 | 1.224 |
| hold_drift_rad | 3 | 2.81503e-06 | 2.8219e-06 | 2.82251e-06 | 2.82266e-06 |
| first_setup_s | 3 | 7.59736 | 17.8814 | 18.7956 | 19.0241 |
| reset_s | 1 | 6.96932 | 6.96932 | 6.96932 | 6.96932 |
