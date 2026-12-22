# TRON2 agent_wait control benchmark

Run `20261222T070305.750519Z` on Ubuntu 24.04.5 LTS x86_64 using tcg.

The batch rate includes guest lifetime and warmup. Steady time spans the first measured lease through the final measured release. Aborted or missing batches suppress rates.

| Backend | Workers | Guest | Clock | Delay ms | Valid | Warmup valid | Batch / h | Steady / h | Efficiency |
|---|---:|---|---|---:|---:|---:|---:|---:|---:|
| isaac | 1 | reuse | sim | 0 | 3/3 | 0/0 | 207.312 | 259.667 | 1.000 |

Kit startup order was **serial**. Worker and all-ready times are outside the episode rates.

RGB capture runs on the physics thread. Tick gaps are measured on the physics thread.

P99 estimates from fewer than 100 samples are limited. The table includes maxima.
Additional distributions and host metrics are in `summary.json`.

## 1 workers, reuse, sim, 0 ms delay

1/1 completed batches, 1 boots, 0 restarts. Errors `{}`.


| Metric | n | P50 | P95 | P99 | Max |
|---|---:|---:|---:|---:|---:|
| lease_wait_s | 3 | 3.64101e-06 | 2.63534e-05 | 2.83723e-05 | 2.8877e-05 |
| boot_s | 1 | 10.1378 | 10.1378 | 10.1378 | 10.1378 |
| setup_s | 3 | 7.21906 | 7.4246 | 7.44287 | 7.44744 |
| episode_s | 3 | 14.1232 | 16.5236 | 16.7369 | 16.7903 |
| wall_s | 3 | 6.67558 | 9.28142 | 9.51305 | 9.57096 |
| sim_s | 3 | 3.692 | 5.2184 | 5.35408 | 5.388 |
| rtf | 3 | 0.55306 | 0.561964 | 0.562755 | 0.562953 |
| command_hz | 3 | 257.805 | 261.525 | 261.855 | 261.938 |
| publish_hz | 3 | 39.7795 | 39.9775 | 39.9951 | 39.9995 |
| missed_slots | 3 | 1 | 1 | 1 | 1 |
| interval_p95_ms | 3 | 26.1099 | 26.1856 | 26.1923 | 26.194 |
| interval_p99_ms | 3 | 26.9012 | 26.9528 | 26.9574 | 26.9585 |
| max_tracking_error_rad | 3 | 0.0060715 | 0.00620017 | 0.00621161 | 0.00621447 |
| final_error_rad | 3 | 3.01792e-05 | 3.16259e-05 | 3.17545e-05 | 3.17866e-05 |
| hold_drift_rad | 3 | 4.80562e-06 | 4.91291e-06 | 4.92245e-06 | 4.92483e-06 |
| wait_wall_s | 3 | 2.00705 | 4.71059 | 4.95091 | 5.01098 |
| wait_sim_s | 3 | 1.148 | 2.6852 | 2.82184 | 2.856 |
| wait_tick_max_ms | 3 | 42.1413 | 42.691 | 42.7398 | 42.752 |
| wait_tick_p95_ms | 3 | 26.1898 | 28.0715 | 28.2387 | 28.2805 |
| motion_tick_max_ms | 3 | 45.4471 | 46.2213 | 46.2902 | 46.3074 |
| discarded_wall_ms | 3 | 2957 | 4041.5 | 4137.9 | 4162 |
| render_submit_max_ms | 3 | 4.90082 | 6.16553 | 6.27795 | 6.30605 |
| render_observed_p95_ms | 3 | 25.5877 | 32.4811 | 33.0938 | 33.247 |
| rendered_frames | 3 | 20 | 47 | 49.4 | 50 |
| skipped_frames | 3 | 0 | 0 | 0 | 0 |
| worker_startup_s | 1 | 6.61656 | 6.61656 | 6.61656 | 6.61656 |
| all_ready_s | 1 | 6.61656 | 6.61656 | 6.61656 | 6.61656 |
| first_setup_s | 1 | 5.92021 | 5.92021 | 5.92021 | 5.92021 |
| reset_s | 2 | 7.33325 | 7.43602 | 7.44516 | 7.44744 |
