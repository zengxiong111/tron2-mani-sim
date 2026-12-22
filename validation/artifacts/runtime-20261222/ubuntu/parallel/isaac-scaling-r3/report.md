# TRON2 scaling control benchmark

Run `20261222T060319.272032Z` on Ubuntu 24.04.5 LTS x86_64 using tcg.

The batch rate includes guest lifetime and warmup. Steady time spans the first measured lease through the final measured release. Aborted or missing batches suppress rates.

| Backend | Workers | Guest | Clock | Delay ms | Valid | Warmup valid | Batch / h | Steady / h | Efficiency |
|---|---:|---|---|---:|---:|---:|---:|---:|---:|
| isaac | 1 | reuse | sim | 0 | 2/2 | 0/0 | 218.324 | 322.941 | 1.000 |
| isaac | 2 | reuse | sim | 0 | 4/4 | 0/0 | 371.106 | 509.376 | 0.850 |

GPUs [0]. Maximum tested **2**, maximum qualified **—**, provisional worker count **—**. No complete qualifying scaling series. Inspect errors, skips and sample counts.

P99 estimates from fewer than 100 samples are limited. The table includes maxima.
Additional distributions and host metrics are in `summary.json`.

## 1 workers, reuse, sim, 0 ms delay

1/1 completed batches, 1 boots, 0 restarts. Errors `{}`.


| Metric | n | P50 | P95 | P99 | Max |
|---|---:|---:|---:|---:|---:|
| lease_wait_s | 2 | 7.16452e-06 | 9.92795e-06 | 1.01736e-05 | 1.0235e-05 |
| boot_s | 1 | 10.317 | 10.317 | 10.317 | 10.317 |
| setup_s | 2 | 5.95657 | 5.97172 | 5.97307 | 5.9734 |
| episode_s | 2 | 11.1475 | 11.1825 | 11.1856 | 11.1864 |
| wall_s | 2 | 4.65426 | 4.6588 | 4.6592 | 4.65931 |
| sim_s | 2 | 2.52 | 2.52 | 2.52 | 2.52 |
| rtf | 2 | 0.54144 | 0.541968 | 0.542015 | 0.542026 |
| command_hz | 2 | 249.064 | 252.685 | 253.007 | 253.087 |
| publish_hz | 2 | 39.3412 | 39.354 | 39.3552 | 39.3554 |
| missed_slots | 2 | 3 | 3 | 3 | 3 |
| interval_p95_ms | 2 | 26.081 | 26.1419 | 26.1473 | 26.1486 |
| interval_p99_ms | 2 | 49.9945 | 50.1991 | 50.2173 | 50.2218 |
| reply_p99_ms | 2 | 16.4463 | 18.0045 | 18.143 | 18.1776 |
| max_tracking_error_rad | 2 | 0.00443788 | 0.00467334 | 0.00469427 | 0.0046995 |
| final_error_rad | 2 | 4.08701e-05 | 4.25585e-05 | 4.27085e-05 | 4.27461e-05 |
| half_sim_s | 2 | 1.104 | 1.104 | 1.104 | 1.104 |
| hold_drift_rad | 2 | 3.44149e-06 | 3.44493e-06 | 3.44523e-06 | 3.44531e-06 |
| first_setup_s | 1 | 5.9734 | 5.9734 | 5.9734 | 5.9734 |
| reset_s | 1 | 5.93973 | 5.93973 | 5.93973 | 5.93973 |

## 2 workers, reuse, sim, 0 ms delay

1/1 completed batches, 2 boots, 0 restarts. Errors `{}`.


| Metric | n | P50 | P95 | P99 | Max |
|---|---:|---:|---:|---:|---:|
| lease_wait_s | 4 | 1.963e-05 | 3.58738e-05 | 3.5898e-05 | 3.5904e-05 |
| boot_s | 2 | 10.2123 | 10.307 | 10.3154 | 10.3175 |
| setup_s | 4 | 6.13872 | 7.26899 | 7.42714 | 7.46668 |
| episode_s | 4 | 13.6905 | 14.8771 | 15.0284 | 15.0662 |
| wall_s | 4 | 6.72499 | 7.03408 | 7.0506 | 7.05473 |
| sim_s | 4 | 2.52 | 2.52 | 2.52 | 2.52 |
| rtf | 4 | 0.375028 | 0.39372 | 0.394847 | 0.395128 |
| command_hz | 4 | 205.511 | 218.106 | 219.624 | 220.003 |
| publish_hz | 4 | 39.2531 | 39.3803 | 39.3817 | 39.382 |
| missed_slots | 4 | 5 | 9.4 | 9.88 | 10 |
| interval_p95_ms | 4 | 27.4116 | 27.6393 | 27.6604 | 27.6657 |
| interval_p99_ms | 4 | 50.1938 | 50.2213 | 50.2252 | 50.2261 |
| reply_p99_ms | 4 | 23.003 | 26.7438 | 26.986 | 27.0466 |
| max_tracking_error_rad | 4 | 0.00413895 | 0.00433921 | 0.00435893 | 0.00436386 |
| final_error_rad | 4 | 4.50689e-05 | 5.00616e-05 | 5.04856e-05 | 5.05916e-05 |
| half_sim_s | 4 | 1.092 | 1.092 | 1.092 | 1.092 |
| hold_drift_rad | 4 | 3.44097e-06 | 3.4525e-06 | 3.45365e-06 | 3.45393e-06 |
| first_setup_s | 2 | 6.13872 | 6.14775 | 6.14855 | 6.14875 |
| reset_s | 2 | 6.66785 | 7.3868 | 7.45071 | 7.46668 |
