# TRON2 agent_wait control benchmark

Run `20261222T060744.519930Z` on Darwin arm64 using hvf.

The batch rate includes guest lifetime and warmup. Steady time spans the first measured lease through the final measured release. Aborted or missing batches suppress rates.

| Backend | Workers | Guest | Clock | Delay ms | Valid | Warmup valid | Batch / h | Steady / h | Efficiency |
|---|---:|---|---|---:|---:|---:|---:|---:|---:|
| mujoco | 1 | reuse | sim | 0 | 5/5 | 0/0 | 227.933 | 230.826 | 1.000 |

P99 estimates from fewer than 100 samples are limited. The table includes maxima.
Additional distributions and host metrics are in `summary.json`.

## 1 workers, reuse, sim, 0 ms delay

1/1 completed batches, 1 boots, 0 restarts. Errors `{}`.


| Metric | n | P50 | P95 | P99 | Max |
|---|---:|---:|---:|---:|---:|
| lease_wait_s | 5 | 3.74997e-06 | 6.82548e-06 | 7.39895e-06 | 7.54232e-06 |
| boot_s | 1 | 0.914568 | 0.914568 | 0.914568 | 0.914568 |
| setup_s | 5 | 2.62296 | 2.70283 | 2.71546 | 2.71862 |
| episode_s | 5 | 10.2555 | 32.1564 | 34.5512 | 35.1499 |
| wall_s | 5 | 7.53665 | 29.5208 | 31.9118 | 32.5096 |
| sim_s | 5 | 7.536 | 29.5192 | 31.9102 | 32.508 |
| rtf | 5 | 0.999907 | 0.999945 | 0.999951 | 0.999952 |
| command_hz | 5 | 295.636 | 299.117 | 299.613 | 299.737 |
| publish_hz | 5 | 39.9259 | 39.956 | 39.9585 | 39.9592 |
| missed_slots | 5 | 0 | 1.6 | 1.92 | 2 |
| interval_p95_ms | 5 | 28.4278 | 28.9615 | 29.0179 | 29.0319 |
| interval_p99_ms | 5 | 29.433 | 44.0203 | 46.929 | 47.6562 |
| max_tracking_error_rad | 5 | 0.00822444 | 0.00829926 | 0.00830321 | 0.0083042 |
| final_error_rad | 5 | 0.000202012 | 0.00024774 | 0.000256744 | 0.000258995 |
| hold_drift_rad | 5 | 1.61231e-05 | 1.61231e-05 | 1.61231e-05 | 1.61231e-05 |
| wait_wall_s | 5 | 5.00165 | 27.0012 | 29.4009 | 30.0008 |
| wait_sim_s | 5 | 5.001 | 27 | 29.4 | 30 |
| first_setup_s | 1 | 2.58797 | 2.58797 | 2.58797 | 2.58797 |
| reset_s | 4 | 2.63132 | 2.70678 | 2.71625 | 2.71862 |
