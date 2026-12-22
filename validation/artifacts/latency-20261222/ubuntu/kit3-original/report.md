# TRON2 scaling control benchmark

Run `20261222T065940.358757Z` on Ubuntu 24.04.5 LTS x86_64 using tcg.

The batch rate includes guest lifetime and warmup. Steady time spans the first measured lease through the final measured release. Aborted or missing batches suppress rates.

| Backend | Workers | Guest | Clock | Delay ms | Valid | Warmup valid | Batch / h | Steady / h | Efficiency |
|---|---:|---|---|---:|---:|---:|---:|---:|---:|
| isaac | 3 | reuse | sim | 0 | 6/6 | 0/0 | 488.524 | 653.905 | — |

GPUs [0]. Maximum tested **3**, maximum qualified **—**, provisional worker count **—**. No complete qualifying scaling series. Inspect errors, skips and sample counts.

P99 estimates from fewer than 100 samples are limited. The table includes maxima.
Additional distributions and host metrics are in `summary.json`.

## 3 workers, reuse, sim, 0 ms delay

1/1 completed batches, 3 boots, 0 restarts. Errors `{}`.


| Metric | n | P50 | P95 | P99 | Max |
|---|---:|---:|---:|---:|---:|
| lease_wait_s | 6 | 2.12825e-05 | 4.68615e-05 | 4.94187e-05 | 5.0058e-05 |
| boot_s | 3 | 10.7362 | 10.8986 | 10.9131 | 10.9167 |
| setup_s | 6 | 7.63321 | 7.77139 | 7.79067 | 7.79549 |
| episode_s | 6 | 16.397 | 16.6471 | 16.6632 | 16.6673 |
| wall_s | 6 | 7.86619 | 8.06615 | 8.07936 | 8.08266 |
| sim_s | 6 | 2.52 | 2.532 | 2.532 | 2.532 |
| rtf | 6 | 0.320366 | 0.334475 | 0.337409 | 0.338142 |
| command_hz | 6 | 181.454 | 189.784 | 191.12 | 191.454 |
| publish_hz | 6 | 37.8448 | 38.3795 | 38.4918 | 38.5198 |
| missed_slots | 6 | 17 | 26 | 27.6 | 28 |
| interval_p95_ms | 6 | 47.9882 | 49.8023 | 49.9623 | 50.0023 |
| interval_p99_ms | 6 | 51.3204 | 52.836 | 53.1086 | 53.1768 |
| reply_p99_ms | 6 | 26.3577 | 27.8987 | 27.9748 | 27.9938 |
| max_tracking_error_rad | 6 | 0.00377413 | 0.00383943 | 0.0038438 | 0.00384489 |
| final_error_rad | 6 | 4.22166e-05 | 4.98116e-05 | 5.04718e-05 | 5.06368e-05 |
| half_sim_s | 6 | 1.092 | 1.092 | 1.092 | 1.092 |
| hold_drift_rad | 6 | 3.44143e-06 | 3.44895e-06 | 3.44967e-06 | 3.44985e-06 |
| first_setup_s | 3 | 7.64734 | 7.6939 | 7.69804 | 7.69907 |
| reset_s | 3 | 7.61909 | 7.77785 | 7.79196 | 7.79549 |
