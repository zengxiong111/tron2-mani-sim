# TRON2 agent_wait control benchmark

Run `20261222T060514.189209Z` on Darwin arm64 using hvf.

The batch rate includes guest lifetime and warmup. Steady time spans the first measured lease through the final measured release. Aborted or missing batches suppress rates.

| Backend | Workers | Guest | Clock | Delay ms | Valid | Warmup valid | Batch / h | Steady / h | Efficiency |
|---|---:|---|---|---:|---:|---:|---:|---:|---:|
| mujoco | 1 | reuse | sim | 0 | 4/5 | 0/0 | 186.741 | 189.086 | 1.000 |

P99 estimates from fewer than 100 samples are limited. The table includes maxima.
Additional distributions and host metrics are in `summary.json`.

## 1 workers, reuse, sim, 0 ms delay

1/1 completed batches, 1 boots, 0 restarts. Errors `{'not_reached': 1}`.


| Metric | n | P50 | P95 | P99 | Max |
|---|---:|---:|---:|---:|---:|
| lease_wait_s | 5 | 3.49991e-06 | 5.25769e-06 | 5.28421e-06 | 5.29084e-06 |
| boot_s | 1 | 0.882139 | 0.882139 | 0.882139 | 0.882139 |
| setup_s | 5 | 2.61069 | 2.61963 | 2.62068 | 2.62094 |
| episode_s | 5 | 10.1331 | 32.1565 | 34.5517 | 35.1505 |
| wall_s | 5 | 7.51185 | 29.5448 | 31.9406 | 32.5395 |
| sim_s | 5 | 7.51 | 29.5424 | 31.9381 | 32.537 |
| rtf | 5 | 0.999754 | 0.999917 | 0.999921 | 0.999922 |
| command_hz | 5 | 296.694 | 298.819 | 299.103 | 299.175 |
| publish_hz | 5 | 39.9203 | 39.9322 | 39.9345 | 39.9351 |
| missed_slots | 5 | 0 | 7.2 | 8.64 | 9 |
| interval_p95_ms | 5 | 29.3106 | 59.2219 | 65.1808 | 66.6705 |
| interval_p99_ms | 5 | 29.7278 | 111.154 | 127.418 | 131.484 |
| max_tracking_error_rad | 5 | 0.008189 | 0.00935298 | 0.00955582 | 0.00960653 |
| final_error_rad | 4 | 0.000217539 | 0.000239113 | 0.000239913 | 0.000240114 |
| hold_drift_rad | 5 | 1.61231e-05 | 1.61231e-05 | 1.61231e-05 | 1.61231e-05 |
| wait_wall_s | 5 | 5.00003 | 27.0026 | 29.4026 | 30.0027 |
| wait_sim_s | 5 | 4.999 | 27.002 | 29.402 | 30.002 |
| first_setup_s | 1 | 2.60541 | 2.60541 | 2.60541 | 2.60541 |
| reset_s | 4 | 2.61253 | 2.61995 | 2.62074 | 2.62094 |
