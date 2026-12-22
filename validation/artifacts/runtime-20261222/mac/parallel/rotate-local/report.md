# TRON2 soak control benchmark

Run `20261222T060220.480424Z` on Darwin arm64 using hvf.

The batch rate includes guest lifetime and warmup. Steady time spans the first measured lease through the final measured release. Aborted or missing batches suppress rates.

| Backend | Workers | Guest | Clock | Delay ms | Valid | Warmup valid | Batch / h | Steady / h | Efficiency |
|---|---:|---|---|---:|---:|---:|---:|---:|---:|
| mujoco | 1 | reuse | sim | 0 | 4/4 | 0/0 | 619.783 | 639.399 | 1.000 |

P99 estimates from fewer than 100 samples are limited. The table includes maxima.
Additional distributions and host metrics are in `summary.json`.

## 1 workers, reuse, sim, 0 ms delay

1/1 completed batches, 2 boots, 1 restarts. Errors `{}`.


| Metric | n | P50 | P95 | P99 | Max |
|---|---:|---:|---:|---:|---:|
| lease_wait_s | 4 | 2.52132e-06 | 8.17075e-06 | 8.9007e-06 | 9.08319e-06 |
| boot_s | 2 | 0.68034 | 0.688438 | 0.689158 | 0.689338 |
| setup_s | 4 | 2.61652 | 3.22144 | 3.30637 | 3.32761 |
| episode_s | 4 | 5.46666 | 6.05943 | 6.13937 | 6.15935 |
| wall_s | 4 | 2.50375 | 2.55706 | 2.56446 | 2.56631 |
| sim_s | 4 | 2.5175 | 2.5437 | 2.54634 | 2.547 |
| rtf | 4 | 1.0017 | 1.01298 | 1.01441 | 1.01476 |
| command_hz | 4 | 297.921 | 298.636 | 298.636 | 298.636 |
| publish_hz | 4 | 39.8989 | 40.0377 | 40.0494 | 40.0524 |
| missed_slots | 4 | 0 | 1.7 | 1.94 | 2 |
| interval_p95_ms | 4 | 31.2295 | 33.6252 | 33.741 | 33.77 |
| interval_p99_ms | 4 | 34.3965 | 37.6633 | 38.1112 | 38.2232 |
| reply_p99_ms | 4 | 3.79089 | 6.78826 | 7.02879 | 7.08892 |
| max_tracking_error_rad | 4 | 0.00659609 | 0.0078986 | 0.00807852 | 0.0081235 |
| final_error_rad | 4 | 0.000263177 | 0.000279325 | 0.000279336 | 0.000279339 |
| half_sim_s | 4 | 1.1605 | 1.16185 | 1.16197 | 1.162 |
| hold_drift_rad | 4 | 2.82715e-06 | 2.83033e-06 | 2.83034e-06 | 2.83034e-06 |
| first_setup_s | 2 | 2.96903 | 3.29175 | 3.32043 | 3.32761 |
| reset_s | 2 | 2.61652 | 2.6195 | 2.61976 | 2.61983 |
