# TRON2 agent_wait control benchmark

Run `20261222T065917.566777Z` on Darwin arm64 using hvf.

The batch rate includes guest lifetime and warmup. Steady time spans the first measured lease through the final measured release. Aborted or missing batches suppress rates.

| Backend | Workers | Guest | Clock | Delay ms | Valid | Warmup valid | Batch / h | Steady / h | Efficiency |
|---|---:|---|---|---:|---:|---:|---:|---:|---:|
| mujoco | 1 | reuse | sim | 0 | 9/10 | 0/0 | 210.634 | 211.840 | 1.000 |

RGB capture runs on the dedicated GL thread. Tick gaps are measured on the physics thread.

P99 estimates from fewer than 100 samples are limited. The table includes maxima.
Additional distributions and host metrics are in `summary.json`.

## 1 workers, reuse, sim, 0 ms delay

1/1 completed batches, 1 boots, 0 restarts. Errors `{'communication_fault': 1}`.


| Metric | n | P50 | P95 | P99 | Max |
|---|---:|---:|---:|---:|---:|
| lease_wait_s | 10 | 3.70853e-06 | 7.26108e-06 | 8.3861e-06 | 8.66735e-06 |
| boot_s | 1 | 0.874643 | 0.874643 | 0.874643 | 0.874643 |
| setup_s | 10 | 2.62231 | 2.91312 | 2.92935 | 2.93341 |
| episode_s | 10 | 10.125 | 33.6563 | 34.8206 | 35.1116 |
| wall_s | 10 | 7.52323 | 30.9916 | 32.2092 | 32.5136 |
| sim_s | 10 | 7.5145 | 29.9129 | 31.053 | 31.338 |
| rtf | 9 | 0.995573 | 0.999883 | 0.999923 | 0.999933 |
| command_hz | 9 | 297.653 | 299.463 | 299.492 | 299.499 |
| publish_hz | 9 | 39.9457 | 39.9919 | 39.9965 | 39.9977 |
| missed_slots | 9 | 0 | 0 | 0 | 0 |
| interval_p95_ms | 9 | 28.7383 | 29.0629 | 29.0742 | 29.0771 |
| interval_p99_ms | 9 | 29.7625 | 30.134 | 30.2504 | 30.2795 |
| max_tracking_error_rad | 9 | 0.00823603 | 0.0082555 | 0.00825634 | 0.00825655 |
| final_error_rad | 9 | 0.000233387 | 0.000237679 | 0.000237716 | 0.000237725 |
| hold_drift_rad | 9 | 1.64444e-05 | 1.64446e-05 | 1.64446e-05 | 1.64446e-05 |
| wait_wall_s | 9 | 5.00081 | 24.0027 | 28.8024 | 30.0024 |
| wait_sim_s | 9 | 4.987 | 23.2558 | 27.7128 | 28.827 |
| wait_tick_max_ms | 10 | 32.6805 | 221.938 | 251.576 | 258.985 |
| wait_tick_p95_ms | 10 | 4.70148 | 5.78988 | 5.81617 | 5.82274 |
| motion_tick_max_ms | 9 | 11.1601 | 18.5918 | 21.4338 | 22.1443 |
| discarded_wall_ms | 9 | 15 | 1008 | 1140.8 | 1174 |
| render_submit_max_ms | 10 | 0.190625 | 7.96079 | 12.2395 | 13.3092 |
| render_observed_p95_ms | 10 | 60.5701 | 104.613 | 118.122 | 121.499 |
| rendered_frames | 10 | 50 | 283.85 | 286.37 | 287 |
| skipped_frames | 10 | 1 | 11.65 | 12.73 | 13 |
| worker_startup_s | 1 | 2.59603 | 2.59603 | 2.59603 | 2.59603 |
| all_ready_s | 1 | 2.59603 | 2.59603 | 2.59603 | 2.59603 |
| first_setup_s | 1 | 2.63866 | 2.63866 | 2.63866 | 2.63866 |
| reset_s | 9 | 2.62172 | 2.91537 | 2.9298 | 2.93341 |
