# TRON2 scaling control benchmark

Run `20261222T055444.278707Z` on Ubuntu 24.04.5 LTS x86_64 using tcg.

The batch rate includes guest lifetime and warmup. Steady time spans the first measured lease through the final measured release. Aborted or missing batches suppress rates.

| Backend | Workers | Guest | Clock | Delay ms | Valid | Warmup valid | Batch / h | Steady / h | Efficiency |
|---|---:|---|---|---:|---:|---:|---:|---:|---:|
| isaac | 1 | reuse | sim | 0 | 2/2 | 0/0 | — | — | — |
| isaac | 2 | reuse | sim | 0 | 0/0 | 0/0 | — | — | — |

GPUs [0]. Maximum tested **1**, maximum qualified **—**, provisional worker count **—**. No complete qualifying scaling series. Inspect errors, skips and sample counts.

P99 estimates from fewer than 100 samples are limited. The table includes maxima.
Additional distributions and host metrics are in `summary.json`.

## 1 workers, reuse, sim, 0 ms delay

0/1 completed batches, 1 boots, 0 restarts. Errors `{}`.

- b0000 aborted — worker exited unexpectedly

| Metric | n | P50 | P95 | P99 | Max |
|---|---:|---:|---:|---:|---:|
| lease_wait_s | 2 | 8.47998e-06 | 1.08902e-05 | 1.11044e-05 | 1.1158e-05 |
| boot_s | 1 | 16.6299 | 16.6299 | 16.6299 | 16.6299 |
| setup_s | 2 | 12.8093 | 12.9198 | 12.9296 | 12.9321 |
| episode_s | 2 | 27.3977 | 31.1902 | 31.5273 | 31.6116 |
| wall_s | 2 | 12.8908 | 16.2597 | 16.5591 | 16.634 |
| sim_s | 2 | 2.532 | 2.5428 | 2.54376 | 2.544 |
| rtf | 2 | 0.21421 | 0.269353 | 0.274254 | 0.27548 |
| command_hz | 2 | 104.974 | 153.552 | 157.87 | 158.949 |
| publish_hz | 2 | 25.2881 | 35.2709 | 36.1583 | 36.3801 |
| missed_slots | 2 | 229.5 | 406.35 | 422.07 | 426 |
| interval_p95_ms | 2 | 99.7384 | 144.528 | 148.51 | 149.505 |
| interval_p99_ms | 2 | 122.753 | 186.447 | 192.109 | 193.525 |
| reply_p99_ms | 2 | 78.8256 | 124.162 | 128.192 | 129.199 |
| max_tracking_error_rad | 2 | 0.00414879 | 0.00454447 | 0.00457964 | 0.00458843 |
| final_error_rad | 2 | 3.4816e-05 | 4.30747e-05 | 4.38088e-05 | 4.39923e-05 |
| half_sim_s | 2 | 1.098 | 1.1142 | 1.11564 | 1.116 |
| hold_drift_rad | 2 | 3.4423e-06 | 3.44385e-06 | 3.44399e-06 | 3.44402e-06 |
| first_setup_s | 1 | 12.9321 | 12.9321 | 12.9321 | 12.9321 |
| reset_s | 1 | 12.6865 | 12.6865 | 12.6865 | 12.6865 |

## 2 workers, reuse, sim, 0 ms delay

0/1 completed batches, 0 boots, 0 restarts. Errors `{}`.

- b0001 skipped — stopped after b0000 — worker exited unexpectedly

| Metric | n | P50 | P95 | P99 | Max |
|---|---:|---:|---:|---:|---:|
