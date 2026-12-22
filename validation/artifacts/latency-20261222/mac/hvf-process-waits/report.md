# TRON2 agent_wait control benchmark

Run `20261222T070321.463530Z` on Darwin arm64 using hvf.

The batch rate includes guest lifetime and warmup. Steady time spans the first measured lease through the final measured release. Aborted or missing batches suppress rates.

| Backend | Workers | Guest | Clock | Delay ms | Valid | Warmup valid | Batch / h | Steady / h | Efficiency |
|---|---:|---|---|---:|---:|---:|---:|---:|---:|
| mujoco | 1 | reuse | sim | 0 | 10/10 | 0/0 | 228.991 | 230.768 | 1.000 |

RGB capture runs on the dedicated GL process. Tick gaps are measured on the physics thread.

P99 estimates from fewer than 100 samples are limited. The table includes maxima.
Additional distributions and host metrics are in `summary.json`.

## 1 workers, reuse, sim, 0 ms delay

1/1 completed batches, 1 boots, 0 restarts. Errors `{}`.


| Metric | n | P50 | P95 | P99 | Max |
|---|---:|---:|---:|---:|---:|
| lease_wait_s | 10 | 2.83355e-06 | 1.11231e-05 | 1.45583e-05 | 1.54171e-05 |
| boot_s | 1 | 1.13837 | 1.13837 | 1.13837 | 1.13837 |
| setup_s | 10 | 2.60593 | 2.67836 | 2.7014 | 2.70717 |
| episode_s | 10 | 10.1293 | 35.2819 | 35.313 | 35.3208 |
| wall_s | 10 | 7.53454 | 32.6634 | 32.6824 | 32.6871 |
| sim_s | 10 | 7.533 | 32.3925 | 32.5081 | 32.537 |
| rtf | 10 | 0.999044 | 0.999796 | 0.999801 | 0.999803 |
| command_hz | 10 | 298.26 | 299.812 | 300.008 | 300.057 |
| publish_hz | 10 | 39.9436 | 39.975 | 39.9787 | 39.9796 |
| missed_slots | 10 | 0 | 3.1 | 3.82 | 4 |
| interval_p95_ms | 10 | 28.6294 | 30.4709 | 30.848 | 30.9423 |
| interval_p99_ms | 10 | 29.5767 | 54.5908 | 62.0666 | 63.9356 |
| max_tracking_error_rad | 10 | 0.00821851 | 0.00825793 | 0.0082648 | 0.00826652 |
| final_error_rad | 10 | 0.000222125 | 0.000240089 | 0.000240594 | 0.00024072 |
| hold_drift_rad | 10 | 1.6403e-05 | 1.64445e-05 | 1.64446e-05 | 1.64446e-05 |
| wait_wall_s | 10 | 5.00108 | 30.0031 | 30.0036 | 30.0037 |
| wait_sim_s | 10 | 5 | 29.8454 | 29.9531 | 29.98 |
| wait_tick_max_ms | 10 | 14.0574 | 110.251 | 121.452 | 124.252 |
| wait_tick_p95_ms | 10 | 4.55091 | 5.15635 | 5.32276 | 5.36437 |
| motion_tick_max_ms | 10 | 11.4529 | 68.0814 | 72.5962 | 73.7249 |
| discarded_wall_ms | 10 | 3 | 427.45 | 434.29 | 436 |
| render_submit_max_ms | 10 | 0.212709 | 2.37398 | 2.73146 | 2.82083 |
| render_observed_p95_ms | 10 | 54.0439 | 164.832 | 202.481 | 211.893 |
| rendered_frames | 10 | 50 | 298.2 | 299.64 | 300 |
| skipped_frames | 10 | 0 | 5.1 | 5.82 | 6 |
| worker_startup_s | 1 | 3.65867 | 3.65867 | 3.65867 | 3.65867 |
| all_ready_s | 1 | 3.65867 | 3.65867 | 3.65867 | 3.65867 |
| first_setup_s | 1 | 2.70717 | 2.70717 | 2.70717 | 2.70717 |
| reset_s | 9 | 2.60306 | 2.6392 | 2.64236 | 2.64315 |
