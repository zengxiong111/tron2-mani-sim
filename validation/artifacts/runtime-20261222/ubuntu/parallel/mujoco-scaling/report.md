# TRON2 scaling control benchmark

Run `20261222T055304.773894Z` on Ubuntu 24.04.5 LTS x86_64 using tcg.

The batch rate includes guest lifetime and warmup. Steady time spans the first measured lease through the final measured release. Aborted or missing batches suppress rates.

| Backend | Workers | Guest | Clock | Delay ms | Valid | Warmup valid | Batch / h | Steady / h | Efficiency |
|---|---:|---|---|---:|---:|---:|---:|---:|---:|
| mujoco | 1 | reuse | sim | 0 | 2/2 | 0/0 | 229.967 | 356.426 | 1.000 |
| mujoco | 2 | reuse | sim | 0 | 4/4 | 0/0 | 451.339 | 702.374 | 0.981 |
| mujoco | 4 | reuse | sim | 0 | 8/8 | 0/0 | 863.597 | 1330.908 | 0.939 |

Maximum tested **4**, maximum qualified **—**, provisional worker count **—**. No complete qualifying scaling series. Inspect errors, skips and sample counts.

P99 estimates from fewer than 100 samples are limited. The table includes maxima.
Additional distributions and host metrics are in `summary.json`.

## 1 workers, reuse, sim, 0 ms delay

1/1 completed batches, 1 boots, 0 restarts. Errors `{}`.


| Metric | n | P50 | P95 | P99 | Max |
|---|---:|---:|---:|---:|---:|
| lease_wait_s | 2 | 7.21548e-06 | 1.16304e-05 | 1.20229e-05 | 1.2121e-05 |
| boot_s | 1 | 10.7425 | 10.7425 | 10.7425 | 10.7425 |
| setup_s | 2 | 7.22708 | 7.32588 | 7.33466 | 7.33686 |
| episode_s | 2 | 10.1002 | 10.2093 | 10.219 | 10.2214 |
| wall_s | 2 | 2.55737 | 2.57455 | 2.57607 | 2.57646 |
| sim_s | 2 | 2.5385 | 2.54615 | 2.54683 | 2.547 |
| rtf | 2 | 0.99265 | 0.996325 | 0.996652 | 0.996734 |
| command_hz | 2 | 238.234 | 240.909 | 241.147 | 241.207 |
| publish_hz | 2 | 40.0008 | 40.001 | 40.001 | 40.001 |
| missed_slots | 2 | 0 | 0 | 0 | 0 |
| interval_p95_ms | 2 | 25.0437 | 25.0492 | 25.0497 | 25.0498 |
| interval_p99_ms | 2 | 25.0714 | 25.0814 | 25.0823 | 25.0825 |
| reply_p99_ms | 2 | 28.2372 | 28.29 | 28.2947 | 28.2959 |
| max_tracking_error_rad | 2 | 0.00864155 | 0.00900272 | 0.00903482 | 0.00904285 |
| final_error_rad | 2 | 0.000257125 | 0.000265132 | 0.000265844 | 0.000266022 |
| half_sim_s | 2 | 1.1825 | 1.18475 | 1.18495 | 1.185 |
| hold_drift_rad | 2 | 2.82803e-06 | 2.82803e-06 | 2.82803e-06 | 2.82803e-06 |
| first_setup_s | 1 | 7.11731 | 7.11731 | 7.11731 | 7.11731 |
| reset_s | 1 | 7.33686 | 7.33686 | 7.33686 | 7.33686 |

## 2 workers, reuse, sim, 0 ms delay

1/1 completed batches, 2 boots, 0 restarts. Errors `{}`.


| Metric | n | P50 | P95 | P99 | Max |
|---|---:|---:|---:|---:|---:|
| lease_wait_s | 4 | 2.45799e-06 | 3.34923e-06 | 3.41548e-06 | 3.43204e-06 |
| boot_s | 2 | 10.9398 | 11.1184 | 11.1343 | 11.1383 |
| setup_s | 4 | 7.32774 | 7.42493 | 7.42792 | 7.42867 |
| episode_s | 4 | 10.215 | 10.3391 | 10.3477 | 10.3499 |
| wall_s | 4 | 2.5374 | 2.56201 | 2.56212 | 2.56215 |
| sim_s | 4 | 2.5365 | 2.5529 | 2.55458 | 2.555 |
| rtf | 4 | 0.999192 | 1.00641 | 1.00715 | 1.00733 |
| command_hz | 4 | 226.4 | 238.856 | 239.905 | 240.167 |
| publish_hz | 4 | 39.2012 | 39.5452 | 39.5938 | 39.6059 |
| missed_slots | 4 | 2 | 2.85 | 2.97 | 3 |
| interval_p95_ms | 4 | 25.0633 | 25.0784 | 25.0793 | 25.0795 |
| interval_p99_ms | 4 | 26.5977 | 26.708 | 26.7199 | 26.7229 |
| reply_p99_ms | 4 | 27.6582 | 30.4916 | 30.8633 | 30.9562 |
| max_tracking_error_rad | 4 | 0.00879344 | 0.00959883 | 0.00969423 | 0.00971808 |
| final_error_rad | 4 | 0.000300486 | 0.000312759 | 0.000314076 | 0.000314406 |
| half_sim_s | 4 | 1.1875 | 1.21465 | 1.21813 | 1.219 |
| hold_drift_rad | 4 | 2.80294e-06 | 2.81757e-06 | 2.81849e-06 | 2.81873e-06 |
| first_setup_s | 2 | 6.5174 | 7.17834 | 7.23709 | 7.25177 |
| reset_s | 2 | 7.41619 | 7.42742 | 7.42842 | 7.42867 |

## 4 workers, reuse, sim, 0 ms delay

1/1 completed batches, 4 boots, 0 restarts. Errors `{}`.


| Metric | n | P50 | P95 | P99 | Max |
|---|---:|---:|---:|---:|---:|
| lease_wait_s | 8 | 2.91548e-06 | 6.60075e-06 | 7.88174e-06 | 8.20198e-06 |
| boot_s | 4 | 10.6209 | 11.2487 | 11.3247 | 11.3436 |
| setup_s | 8 | 7.49962 | 7.73194 | 7.74133 | 7.74368 |
| episode_s | 8 | 10.8195 | 11.2913 | 11.3302 | 11.3399 |
| wall_s | 8 | 3.17442 | 3.50095 | 3.56749 | 3.58413 |
| sim_s | 8 | 2.532 | 2.5518 | 2.55516 | 2.556 |
| rtf | 8 | 0.795873 | 0.919094 | 0.923232 | 0.924267 |
| command_hz | 8 | 164.478 | 186.305 | 186.835 | 186.968 |
| publish_hz | 8 | 38.1389 | 39.3781 | 39.5885 | 39.6411 |
| missed_slots | 8 | 6 | 10.65 | 10.93 | 11 |
| interval_p95_ms | 8 | 25.172 | 50.0021 | 50.0063 | 50.0073 |
| interval_p99_ms | 8 | 50.0243 | 50.0908 | 50.1088 | 50.1132 |
| reply_p99_ms | 8 | 38.9936 | 45.5337 | 46.6691 | 46.9529 |
| max_tracking_error_rad | 8 | 0.00964465 | 0.0113412 | 0.011689 | 0.0117759 |
| final_error_rad | 8 | 0.000294043 | 0.000438944 | 0.000477613 | 0.00048728 |
| half_sim_s | 8 | 1.194 | 1.2284 | 1.23288 | 1.234 |
| hold_drift_rad | 8 | 2.8209e-06 | 2.83169e-06 | 2.83263e-06 | 2.83287e-06 |
| first_setup_s | 4 | 7.49962 | 7.69264 | 7.70664 | 7.71014 |
| reset_s | 4 | 6.966 | 7.73435 | 7.74182 | 7.74368 |
