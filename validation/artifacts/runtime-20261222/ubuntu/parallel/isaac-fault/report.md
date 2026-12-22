# TRON2 fault control benchmark

Run `20261222T060943.285069Z` on Ubuntu 24.04.5 LTS x86_64 using tcg.

The batch rate includes guest lifetime and warmup. Steady time spans the first measured lease through the final measured release. Aborted or missing batches suppress rates.

| Backend | Workers | Guest | Clock | Delay ms | Valid | Warmup valid | Batch / h | Steady / h | Efficiency |
|---|---:|---|---|---:|---:|---:|---:|---:|---:|
| isaac | 2 | reuse | sim | 0 | 3/4 | 0/0 | 188.555 | 240.167 | — |

P99 estimates from fewer than 100 samples are limited. The table includes maxima.
Additional distributions and host metrics are in `summary.json`.

## 2 workers, reuse, sim, 0 ms delay

1/1 completed batches, 3 boots, 1 restarts. Errors `{'injected_disconnect': 1}`.


| Metric | n | P50 | P95 | P99 | Max |
|---|---:|---:|---:|---:|---:|
| lease_wait_s | 4 | 8.32349e-06 | 1.60774e-05 | 1.66011e-05 | 1.6732e-05 |
| boot_s | 3 | 11.5227 | 11.9017 | 11.9354 | 11.9438 |
| setup_s | 4 | 7.50179 | 15.4516 | 16.5629 | 16.8407 |
| episode_s | 4 | 18.6683 | 31.0998 | 32.0156 | 32.2446 |
| wall_s | 3 | 5.28098 | 6.67665 | 6.80071 | 6.83172 |
| sim_s | 3 | 2.52 | 2.52 | 2.52 | 2.52 |
| rtf | 3 | 0.477185 | 0.519092 | 0.522817 | 0.523749 |
| command_hz | 3 | 223.47 | 243.079 | 244.822 | 245.258 |
| publish_hz | 3 | 39.1599 | 39.2311 | 39.2374 | 39.239 |
| missed_slots | 3 | 4 | 10.3 | 10.86 | 11 |
| interval_p95_ms | 3 | 26.8582 | 27.8466 | 27.9344 | 27.9564 |
| interval_p99_ms | 3 | 50.2581 | 50.8393 | 50.891 | 50.9039 |
| reply_p99_ms | 3 | 20.086 | 20.706 | 20.7611 | 20.7749 |
| max_tracking_error_rad | 3 | 0.00421501 | 0.00477263 | 0.0048222 | 0.00483459 |
| final_error_rad | 3 | 4.43499e-05 | 5.05526e-05 | 5.1104e-05 | 5.12418e-05 |
| half_sim_s | 3 | 1.104 | 1.104 | 1.104 | 1.104 |
| hold_drift_rad | 3 | 3.4549e-06 | 3.4549e-06 | 3.4549e-06 | 3.4549e-06 |
| first_setup_s | 3 | 7.58043 | 15.9147 | 16.6555 | 16.8407 |
| reset_s | 1 | 7.42314 | 7.42314 | 7.42314 | 7.42314 |
