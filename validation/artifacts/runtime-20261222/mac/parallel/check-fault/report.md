# TRON2 fault control benchmark

Run `20261222T055719.903592Z` on Darwin arm64 using hvf.

The batch rate includes guest lifetime and warmup. Steady time spans the first measured lease through the final measured release. Aborted or missing batches suppress rates.

| Backend | Workers | Guest | Clock | Delay ms | Valid | Warmup valid | Batch / h | Steady / h | Efficiency |
|---|---:|---|---|---:|---:|---:|---:|---:|---:|
| mujoco | 2 | reuse | sim | 0 | 3/4 | 0/0 | 695.765 | 744.089 | — |

P99 estimates from fewer than 100 samples are limited. The table includes maxima.
Additional distributions and host metrics are in `summary.json`.

## 2 workers, reuse, sim, 0 ms delay

1/1 completed batches, 3 boots, 1 restarts. Errors `{'injected_disconnect': 1}`.


| Metric | n | P50 | P95 | P99 | Max |
|---|---:|---:|---:|---:|---:|
| lease_wait_s | 4 | 3.02121e-06 | 7.25826e-06 | 7.81817e-06 | 7.95815e-06 |
| boot_s | 3 | 0.926462 | 0.934472 | 0.935184 | 0.935362 |
| setup_s | 4 | 2.81358 | 3.35999 | 3.43608 | 3.45511 |
| episode_s | 4 | 5.83043 | 8.71811 | 9.0605 | 9.1461 |
| wall_s | 3 | 2.50828 | 2.52918 | 2.53103 | 2.5315 |
| sim_s | 3 | 2.509 | 2.5297 | 2.53154 | 2.532 |
| rtf | 3 | 1.0002 | 1.00028 | 1.00029 | 1.00029 |
| command_hz | 3 | 298.989 | 299.43 | 299.469 | 299.479 |
| publish_hz | 3 | 39.9291 | 39.9475 | 39.9492 | 39.9496 |
| missed_slots | 3 | 0 | 0 | 0 | 0 |
| interval_p95_ms | 3 | 28.7392 | 28.794 | 28.7989 | 28.8001 |
| interval_p99_ms | 3 | 29.6544 | 29.7763 | 29.7872 | 29.7899 |
| reply_p99_ms | 3 | 1.88636 | 3.22139 | 3.34006 | 3.36973 |
| max_tracking_error_rad | 3 | 0.00653576 | 0.00669709 | 0.00671143 | 0.00671501 |
| final_error_rad | 3 | 0.000271773 | 0.000272896 | 0.000272996 | 0.000273021 |
| half_sim_s | 3 | 1.161 | 1.1646 | 1.16492 | 1.165 |
| hold_drift_rad | 3 | 2.83561e-06 | 2.83561e-06 | 2.83561e-06 | 2.83561e-06 |
| first_setup_s | 3 | 2.821 | 3.39169 | 3.44242 | 3.45511 |
| reset_s | 1 | 2.55014 | 2.55014 | 2.55014 | 2.55014 |
