"""Short RGB contention probe. Set PYTHONPATH to the checkout under test."""

import argparse
import json
from pathlib import Path
import time
from unittest.mock import patch

import mujoco
import numpy as np

from examples import parallel_benchmark as bench
from tron2_sim.runner import SimulationLoop


def peak_advance(stamps):
    """Largest number of completed 1 ms steps inside one 25 ms Servo period."""
    left = peak = 0
    for t, step in stamps:
        while t - stamps[left][0] > .025:
            left += 1
        peak = max(peak, step - stamps[left][1])
    return peak


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--count", default=5, type=int)
    parser.add_argument("--readback-ms", choices=(0, 50), default=0, type=int)
    parser.add_argument("--stall-ms", choices=(0, 161), default=0, type=int)
    args = parser.parse_args()
    render, tick, wait = mujoco.Renderer.render, SimulationLoop.tick, bench._agent_wait
    metrics, stamps = [], []
    wait_s = .8
    motion_start = None
    injected = False

    def delayed(self, *a, **kw):
        frame = render(self, *a, **kw)
        if args.readback_ms:
            time.sleep(args.readback_ms / 1000)
        return frame

    def measured(self, *a, **kw):
        nonlocal injected, motion_start
        if args.stall_ms and not injected:
            if motion_start is None and self.runtime.health().active_action_id:
                motion_start = self.steps
            if motion_start is not None and self.steps - motion_start >= 725:
                time.sleep(args.stall_ms / 1000)
                injected = True
        feedback = tick(self, *a, **kw)
        stamps.append((time.monotonic(), self.steps))
        return feedback

    def probe(env, row, *a, **kw):
        nonlocal injected, motion_start
        stamps.clear()
        motion_start, injected = None, False
        try:
            wait(env, row, *a, **kw)
        finally:
            gaps = np.diff([t for t, _ in stamps if t - stamps[0][0] < wait_s]) * 1000
            item = dict(index=row["index"], p95_ms=float(np.percentile(gaps, 95)) if len(gaps) else None,
                        max_ms=float(max(gaps)) if len(gaps) else None, n=len(gaps),
                        frames=row.get("rendered_frames"), motion=row.get("motion_status"),
                        delay_s=args.readback_ms / 1000)
            if args.stall_ms:
                item.update(stall_ms=args.stall_ms if injected else 0,
                            peak_advance_ms=peak_advance([(t, s) for t, s in stamps
                                                          if motion_start is not None and s >= motion_start]))
            metrics.append(item)
            print(item, flush=True)

    cli = ["--backend", "mujoco", "--matrix", "agent_wait", "--workers", "1", "--render",
           "--episodes-per-worker", str(args.count), "--out", str(args.out)]
    print("Benchmark", bench.__file__, flush=True)
    with patch.object(mujoco.Renderer, "render", delayed), patch.object(SimulationLoop, "tick", measured), \
            patch.object(bench, "_agent_wait", probe), patch.object(bench, "WAITS", (wait_s,)):
        rc = bench.main(cli)
    (args.out / "gaps.json").write_text(json.dumps(metrics, indent=2, allow_nan=False) + "\n")
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
