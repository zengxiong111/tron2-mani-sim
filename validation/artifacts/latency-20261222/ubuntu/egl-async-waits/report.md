# TRON2 agent_wait control benchmark

Run `20261222T070713.054224Z` on Ubuntu 24.04.5 LTS x86_64 using tcg.

The batch rate includes guest lifetime and warmup. Steady time spans the first measured lease through the final measured release. Aborted or missing batches suppress rates.

| Backend | Workers | Guest | Clock | Delay ms | Valid | Warmup valid | Batch / h | Steady / h | Efficiency |
|---|---:|---|---|---:|---:|---:|---:|---:|---:|
| mujoco | 1 | reuse | sim | 0 | 5/5 | 0/0 | 161.153 | 178.926 | 1.000 |

RGB capture runs on the dedicated GL thread. Tick gaps are measured on the physics thread.

P99 estimates from fewer than 100 samples are limited. The table includes maxima.
Additional distributions and host metrics are in `summary.json`.

## 1 workers, reuse, sim, 0 ms delay

1/1 completed batches, 1 boots, 0 restarts. Errors `{}`.


| Metric | n | P50 | P95 | P99 | Max |
|---|---:|---:|---:|---:|---:|
| lease_wait_s | 5 | 2.92098e-06 | 1.08834e-05 | 1.23991e-05 | 1.2778e-05 |
| boot_s | 1 | 10.7287 | 10.7287 | 10.7287 | 10.7287 |
| setup_s | 5 | 7.21938 | 7.28917 | 7.30079 | 7.30369 |
| episode_s | 5 | 15.1411 | 35.8357 | 38.2064 | 38.7991 |
| wall_s | 5 | 7.92142 | 30.002 | 32.3808 | 32.9755 |
| sim_s | 5 | 6.831 | 26.4196 | 28.5183 | 29.043 |
| rtf | 5 | 0.879511 | 0.903132 | 0.907609 | 0.908728 |
| command_hz | 5 | 243.7 | 253.791 | 254.449 | 254.613 |
| publish_hz | 5 | 39.3488 | 39.6579 | 39.6592 | 39.6595 |
| missed_slots | 5 | 2 | 3.6 | 3.92 | 4 |
| interval_p95_ms | 5 | 25.0596 | 25.0902 | 25.0959 | 25.0974 |
| interval_p99_ms | 5 | 45.0739 | 49.5556 | 49.9151 | 50.005 |
| max_tracking_error_rad | 5 | 0.00860379 | 0.00956493 | 0.00958373 | 0.00958843 |
| final_error_rad | 5 | 0.000187717 | 0.000196742 | 0.000197908 | 0.000198199 |
| hold_drift_rad | 5 | 1.63289e-05 | 1.64476e-05 | 1.64513e-05 | 1.64523e-05 |
| wait_wall_s | 5 | 5.00201 | 27.0048 | 29.4046 | 30.0045 |
| wait_sim_s | 5 | 4.277 | 23.877 | 25.9826 | 26.509 |
| wait_tick_max_ms | 5 | 31.3719 | 37.4643 | 37.6608 | 37.7099 |
| wait_tick_p95_ms | 5 | 18.8211 | 21.1339 | 21.5565 | 21.6622 |
| motion_tick_max_ms | 5 | 35.7366 | 38.9641 | 39.0702 | 39.0967 |
| discarded_wall_ms | 5 | 1086 | 3578.4 | 3858.88 | 3929 |
| render_submit_max_ms | 5 | 0.047008 | 0.053715 | 0.0546798 | 0.054921 |
| render_observed_p95_ms | 5 | 20.3704 | 23.3122 | 23.3379 | 23.3443 |
| rendered_frames | 5 | 50 | 270 | 294 | 300 |
| skipped_frames | 5 | 0 | 0 | 0 | 0 |
| worker_startup_s | 1 | 1.52827 | 1.52827 | 1.52827 | 1.52827 |
| all_ready_s | 1 | 1.52827 | 1.52827 | 1.52827 | 1.52827 |
| first_setup_s | 1 | 7.2311 | 7.2311 | 7.2311 | 7.2311 |
| reset_s | 4 | 6.54657 | 7.29104 | 7.30116 | 7.30369 |
