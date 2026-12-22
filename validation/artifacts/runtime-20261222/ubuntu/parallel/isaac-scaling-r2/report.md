# TRON2 scaling control benchmark

Run `20261222T055750.870702Z` on Ubuntu 24.04.5 LTS x86_64 using tcg.

The batch rate includes guest lifetime and warmup. Steady time spans the first measured lease through the final measured release. Aborted or missing batches suppress rates.

| Backend | Workers | Guest | Clock | Delay ms | Valid | Warmup valid | Batch / h | Steady / h | Efficiency |
|---|---:|---|---|---:|---:|---:|---:|---:|---:|
| isaac | 1 | reuse | sim | 0 | 2/2 | 0/0 | 206.511 | 294.866 | 1.000 |
| isaac | 2 | reuse | sim | 0 | 0/0 | 0/0 | — | — | — |

GPUs [0]. Maximum tested **1**, maximum qualified **—**, provisional worker count **—**. No complete qualifying scaling series. Inspect errors, skips and sample counts.

P99 estimates from fewer than 100 samples are limited. The table includes maxima.
Additional distributions and host metrics are in `summary.json`.

## 1 workers, reuse, sim, 0 ms delay

1/1 completed batches, 1 boots, 0 restarts. Errors `{}`.


| Metric | n | P50 | P95 | P99 | Max |
|---|---:|---:|---:|---:|---:|
| lease_wait_s | 2 | 2.13035e-05 | 3.44853e-05 | 3.56571e-05 | 3.595e-05 |
| boot_s | 1 | 10.1316 | 10.1316 | 10.1316 | 10.1316 |
| setup_s | 2 | 7.27709 | 7.35217 | 7.35885 | 7.36052 |
| episode_s | 2 | 12.2089 | 12.316 | 12.3255 | 12.3279 |
| wall_s | 2 | 4.34339 | 4.37275 | 4.37536 | 4.37601 |
| sim_s | 2 | 2.526 | 2.5314 | 2.53188 | 2.532 |
| rtf | 2 | 0.581596 | 0.584285 | 0.584524 | 0.584584 |
| command_hz | 2 | 261.594 | 264.357 | 264.603 | 264.664 |
| publish_hz | 2 | 39.6426 | 39.7515 | 39.7612 | 39.7636 |
| missed_slots | 2 | 1.5 | 1.95 | 1.99 | 2 |
| interval_p95_ms | 2 | 26.0671 | 26.1007 | 26.1036 | 26.1044 |
| interval_p99_ms | 2 | 27.0741 | 27.0753 | 27.0755 | 27.0755 |
| reply_p99_ms | 2 | 14.4009 | 17.8414 | 18.1472 | 18.2237 |
| max_tracking_error_rad | 2 | 0.0043601 | 0.00436158 | 0.00436171 | 0.00436175 |
| final_error_rad | 2 | 3.45537e-05 | 4.04552e-05 | 4.09798e-05 | 4.11109e-05 |
| half_sim_s | 2 | 1.104 | 1.104 | 1.104 | 1.104 |
| hold_drift_rad | 2 | 3.44601e-06 | 3.44948e-06 | 3.44979e-06 | 3.44987e-06 |
| first_setup_s | 1 | 7.36052 | 7.36052 | 7.36052 | 7.36052 |
| reset_s | 1 | 7.19367 | 7.19367 | 7.19367 | 7.19367 |

## 2 workers, reuse, sim, 0 ms delay

0/1 completed batches, 0 boots, 0 restarts. Errors `{}`.

- b0001 aborted — BrokenBarrierError:  | worker exited unexpectedly | incomplete batch

| Metric | n | P50 | P95 | P99 | Max |
|---|---:|---:|---:|---:|---:|
