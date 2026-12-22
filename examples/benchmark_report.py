"""Recompute TRON2 batch throughput and provisional scaling candidates from raw logs."""

import argparse
from collections import Counter, defaultdict
import csv
import json
import math
from pathlib import Path

import numpy as np

LABELS = ("backend", "model", "workload", "clock", "reuse", "delay_ms", "render", "gpu_ids")
METRICS = ("lease_wait_s", "boot_s", "setup_s", "episode_s", "wall_s", "sim_s",
           "rtf", "command_hz", "publish_hz", "missed_slots", "interval_p95_ms",
           "interval_p99_ms", "reply_p99_ms", "max_tracking_error_rad",
           "final_error_rad", "half_sim_s", "hold_drift_rad", "wait_wall_s", "wait_sim_s")


def distribution(values):
    values = [v for v in values if v is not None and math.isfinite(v)]
    if not values:
        return None
    p50, p95, p99 = np.percentile(values, [50, 95, 99])
    return dict(n=len(values), p50=float(p50), p95=float(p95), p99=float(p99),
                max=max(values), limited_p99=len(values) < 100)


def valid(row):
    error = row.get("final_error_rad")
    return (row["status"] == "ok" and error is not None and math.isfinite(error)
            and 0 <= error < 0.005)


def _cell(batches, rows):
    """Count each started attempt once. The concurrent denominator is batch time."""
    # Early logs repeated the guest's boot duration on every checkout.
    # Preserve the raw records and count it only once per guest.
    boots = set()
    normalized = []
    for row in sorted(rows, key=lambda r: r["index"]):
        if row["reuse"] and row.get("boot_s") is not None and row.get("ports"):
            key = row["batch_id"], row["worker_id"], tuple(row["ports"]), row["boot_s"]
            if key in boots:
                row = dict(row, boot_s=None)
            boots.add(key)
        normalized.append(row)
    rows = normalized
    warmup = [r for r in rows if r["warmup"]]
    measured = [r for r in rows if not r["warmup"]]
    n = len(measured)
    passed = sum(map(valid, measured))
    total = sum(b.get("elapsed_s", 0) for b in batches)
    steady = sum(b.get("steady_s", 0) for b in batches)
    complete = all(b["status"] == "completed" for b in batches)
    rate = passed / n if n else None
    errors = Counter(r.get("error_code") or "tracking_error" for r in measured if not valid(r))
    setup = {key: distribution(r.get(key) for r in measured) for key in METRICS}
    if any("wait_tick_max_ms" in r for r in measured):
        for key in ("wait_tick_max_ms", "wait_tick_p95_ms", "motion_tick_max_ms", "discarded_wall_ms",
                    "render_submit_max_ms", "render_observed_p95_ms", "rendered_frames", "skipped_frames"):
            setup[key] = distribution(r.get(key) for r in measured)
    workers = [w for b in batches for w in b.get("processes", []) if w.get("startup_status") == "ready"]
    if workers:
        setup["worker_startup_s"] = distribution(w.get("startup_s") for w in workers)
        # Include serial launch offsets. Do not sum overlapping worker times.
        setup["all_ready_s"] = distribution(
            max(w["ready_at"] for w in b["processes"]) - min(w["launched_at"] for w in b["processes"])
            for b in batches if len(b.get("processes", [])) == b["workers"]
            and all(w.get("startup_status") == "ready" for w in b["processes"]))
    # A disposable guest and a replacement after rotation both start cold,
    # even when the worker has already executed other episodes.
    def first_activation(r):
        return not r["reuse"] or r["index"] == 0 or r.get("boot_s") is not None

    setup["first_setup_s"] = distribution(r.get("setup_s") for r in rows if first_activation(r))
    setup["reset_s"] = distribution(r.get("setup_s") for r in rows if not first_activation(r))
    fields = {k: batches[0].get(k) for k in (*LABELS, "workers")}
    stable = bool(complete and n and rate >= .99 and all(map(valid, warmup))
                  and not any(r["status"] == "ok" and not valid(r) for r in measured))
    return dict(**fields, attempts=n, valid=passed, valid_fraction=rate,
                errors=dict(errors), warmup=len(warmup), warmup_valid=sum(map(valid, warmup)),
                batches=len(batches), measured_batches=sum(b["status"] == "completed" for b in batches),
                incomplete=[dict(batch_id=b["batch_id"], status=b["status"], reason=b.get("reason"))
                            for b in batches if b["status"] != "completed"],
                boots=sum(b.get("boots", 0) for b in batches),
                restarts=sum(b.get("restarts", 0) for b in batches),
                elapsed_s=total, steady_s=steady, metrics=setup,
                per_hour=3600 * passed / total if total and complete and n else None,
                steady_per_hour=3600 * passed / steady if steady and complete and n else None,
                stable=stable and fields["workload"] != "fault")


def summarize(batches, episodes):
    groups, by_batch = defaultdict(list), defaultdict(list)
    lookup = {b["batch_id"]: b for b in batches}
    if len(lookup) != len(batches):
        raise ValueError("duplicate batch")
    seen = set()
    for row in episodes:
        batch = lookup[row["batch_id"]]
        if any(row.get(k) != batch.get(k) for k in (*LABELS, "workers")):
            raise ValueError("episode and batch labels disagree")
        identity = row["batch_id"], row["worker_id"], row["index"]
        if identity in seen:
            raise ValueError("duplicate attempt")
        seen.add(identity)
        by_batch[row["batch_id"]].append(row)
    for b in batches:
        attempts = by_batch[b["batch_id"]]
        if b["status"] == "completed":
            expected = b.get("episodes")
            if (not math.isfinite(b["elapsed_s"]) or b["elapsed_s"] <= 0
                    or len(attempts) != b.get("attempts", len(attempts))
                    or (expected and len(attempts) != b["workers"] * (expected + b["warmup"]))):
                raise ValueError(f"inconsistent batch duration or count for {b['batch_id']}")
            for row in attempts:
                if (not 0 <= row["worker_id"] < b["workers"] or row["index"] < 0
                        or (expected and row["index"] >= expected + b["warmup"])
                        or row["warmup"] != (row["index"] < b["warmup"])):
                    raise ValueError(f"inconsistent worker, index or warmup for {b['batch_id']}")
        key = tuple(json.dumps(b.get(k)) for k in LABELS)
        groups[key, b["workers"]].append(b)

    families = defaultdict(list)
    for (key, workers), batch_list in groups.items():
        rows = [r for b in batch_list for r in by_batch[b["batch_id"]]]
        cell = _cell(batch_list, rows)
        # Tiny smoke runs must not generate a machine sizing recommendation.
        cell["sizing_sample"] = (cell["workload"] == "scaling" and len(batch_list) >= 3 and
                                 all(b.get("warmup", 0) >= 2 and b.get("episodes", 0) >= 10
                                     for b in batch_list))
        families[key].append(cell)
    capacities = []
    for cells in families.values():
        base = next((c["per_hour"] for c in cells if c["workers"] == 1), None)
        for c in cells:
            c["efficiency"] = c["per_hour"] / (base * c["workers"]) if base and c["per_hour"] is not None else None
        if cells[0]["workload"] == "scaling":
            qualified = [c for c in cells if c["stable"] and c["sizing_sample"] and c["per_hour"]]
            peak = max((c["per_hour"] for c in qualified), default=0)
            candidates = [c["workers"] for c in qualified if c["per_hour"] >= .95 * peak]
            capacities.append(dict(
                **{k: cells[0][k] for k in LABELS},
                max_tested=max((c["workers"] for c in cells if c["attempts"]), default=None),
                max_stable=max((c["workers"] for c in qualified), default=None),
                candidate=min(candidates, default=None),
                reason=("Requires a separate soak and fault run" if candidates
                        else "No complete qualifying scaling series. Inspect errors, skips and sample counts.")))
    return dict(cells=[c for family in families.values() for c in family], capacities=capacities)


def _read(path):
    with path.open() as f:
        return [json.loads(line) for line in f if line.strip()]


def report(directory, output):
    manifest = json.loads((directory / "manifest.json").read_text())
    planned = {b["batch_id"]: dict(b, status="missing", reason="no batch result") for b in manifest["plan"]}
    actual = _read(directory / "batches.jsonl")
    if len({b["batch_id"] for b in actual}) != len(actual):
        raise ValueError("duplicate batch record")
    for batch in actual:
        if batch["batch_id"] not in planned or batch["run_id"] != manifest["run_id"]:
            raise ValueError("foreign batch")
        planned[batch["batch_id"]] = batch
    episodes = _read(directory / "episodes.jsonl")
    if any(r["run_id"] != manifest["run_id"] for r in episodes):
        raise ValueError("foreign episode")
    summary = summarize(list(planned.values()), episodes)
    summary["run_id"] = manifest["run_id"]
    with (directory / "resources.csv").open() as f:
        samples = list(csv.DictReader(f))
    summary["resources"] = {
        k: distribution(float(r[k]) for r in samples if r.get(k))
        for k in ("host_cpu_pct", "tree_rss_mib", "gpu_used_mib", "gpu_util_pct")}
    lines = [f"# TRON2 {manifest['matrix']} control benchmark", "",
             f"Run `{manifest['run_id']}` on {manifest['host']} using {manifest['acceleration']}.",
             "", "The batch rate includes guest lifetime and warmup. Steady time spans the first measured "
             "lease through the final measured release. Aborted or missing batches suppress rates.",
             "", "| Backend | Workers | Guest | Clock | Delay ms | Valid | Warmup valid | Batch / h | Steady / h | Efficiency |",
             "|---|---:|---|---|---:|---:|---:|---:|---:|---:|"]
    for c in summary["cells"]:
        rates = [f"{c[k]:.3f}" if c[k] is not None else "—" for k in ("per_hour", "steady_per_hour", "efficiency")]
        lines.append(f"| {c['backend']} | {c['workers']} | {'reuse' if c['reuse'] else 'fresh'} | "
                     f"{c['clock']} | {c['delay_ms']} | {c['valid']}/{c['attempts']} | "
                     f"{c['warmup_valid']}/{c['warmup']} | " + " | ".join(rates) + " |")
    lines.append("")
    options = manifest.get("options", {})
    if "kit_startup" in options and options["backend"] == "isaac":
        lines.extend([f"Kit startup order was **{options['kit_startup']}**. "
                      "Worker and all-ready times are outside the episode rates.", ""])
    if "inline_render" in options and options.get("render"):
        mode = "physics thread" if options["backend"] == "isaac" or options["inline_render"] else "dedicated GL thread"
        if options.get("render_process"):
            mode = "dedicated GL process"
        lines.extend([f"RGB capture runs on the {mode}. Tick gaps are measured on the physics thread.", ""])
    for c in summary["capacities"]:
        gpu = f"GPUs {c['gpu_ids']}. " if c["gpu_ids"] else ""
        lines.extend([f"{gpu}Maximum tested **{c['max_tested'] or '—'}**, "
                      f"maximum qualified **{c['max_stable'] or '—'}**, "
                      f"provisional worker count **{c['candidate'] or '—'}**. {c['reason']}", ""])
    lines.extend(["P99 estimates from fewer than 100 samples are limited. The table includes maxima.",
                  "Additional distributions and host metrics are in `summary.json`.", ""])
    for c in summary["cells"]:
        lines.extend([f"## {c['workers']} workers, {'reuse' if c['reuse'] else 'fresh'}, "
                      f"{c['clock']}, {c['delay_ms']} ms delay", "",
                      f"{c['measured_batches']}/{c['batches']} completed batches, "
                      f"{c['boots']} boots, {c['restarts']} restarts. Errors `{c['errors']}`.", ""])
        for b in c["incomplete"]:
            lines.append(f"- {b['batch_id']} {b['status']} — {b['reason']}")
        lines.extend(["", "| Metric | n | P50 | P95 | P99 | Max |", "|---|---:|---:|---:|---:|---:|"])
        for key, dist in c["metrics"].items():
            if dist is not None:
                values = " | ".join(f"{dist[k]:.6g}" for k in ("p50", "p95", "p99", "max"))
                lines.append(f"| {key} | {dist['n']} | {values} |")
        lines.append("")
    (directory / "summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    output.write_text("\n".join(lines) + "\n")
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", required=True, type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    result = report(args.input, args.output or args.input / "report.md")
    print(result["run_id"], args.input / "summary.json")
    return int(any(c["incomplete"] or set(c["errors"]) - {"injected_disconnect"}
                   or c["warmup_valid"] != c["warmup"] for c in result["cells"]))


if __name__ == "__main__":
    raise SystemExit(main())
