"""Offline coverage of the same aggregation and worker path used for live runs."""

from contextlib import contextmanager, redirect_stdout
import io
import json
import os
from pathlib import Path
from types import SimpleNamespace
import tempfile
import time
import unittest
from unittest.mock import patch

from examples import parallel_benchmark as bench
from examples.benchmark_report import report, summarize


def config(matrix, *args):
    return bench.options(["--backend", "mujoco", "--matrix", matrix, *args])


class _Pool:
    boots, restarts = 1, 0
    ports = ()

    def __init__(self, *args, **kwargs):
        pass

    def __enter__(self):
        return self

    def __exit__(self, *args):
        pass

    @contextmanager
    def acquire(self, plant):
        runtime = SimpleNamespace(snapshot=lambda: SimpleNamespace(episode_id=1))
        yield SimpleNamespace(setup_s=1, lease_wait_s=.01, boot_s=.5, ports=self.ports, runtime=runtime)


def _mock_kit(batch, worker, *args):
    """Simulate fast shutdown in a spawned interpreter only."""
    if bench.mp.parent_process() is None:
        raise AssertionError("mock Kit requires a spawned child")
    if batch["mode"] == "early" and worker == 0:
        os._exit(0)
    if batch["mode"] == "late_exit" and worker == 1:
        os._exit(2)
    if batch["mode"] == "startup_hang" and worker == 1:
        time.sleep(15)

    def camera(*_, **kwargs):
        time.sleep(.1)
        (args[0].out / f"camera-{worker}").write_text(str(time.monotonic()))

    def trajectory(*_, **kwargs):
        if batch["mode"] == "overlap":
            (args[0].out / f"trial-{worker}").touch()
            deadline = time.monotonic() + 3
            while not (args[0].out / f"trial-{1 - worker}").exists():
                if time.monotonic() > deadline:
                    raise TimeoutError("measured phases did not overlap")
                time.sleep(.01)
        return {"final_error_rad": .001}

    def close():
        if batch["mode"] == "hang":
            time.sleep(10)
        os._exit(0)

    plant = SimpleNamespace(close=close, version="fake", time=0)
    with patch.object(bench, "VMPool", _Pool), patch.object(bench, "create_plant", return_value=plant), \
            patch.object(bench, "_camera", camera), patch.object(bench, "trajectory", trajectory):
        bench._worker(batch, worker, *args)


def data(batch, elapsed=60, failures=()):
    rows = []
    for worker in range(batch["workers"]):
        for i in range(batch["warmup"] + batch["episodes"]):
            error = (worker, i) in failures
            rows.append(dict(batch, worker_id=worker, index=i, warmup=i < batch["warmup"],
                             status="failed" if error else "ok",
                             error_code="communication_fault" if error else None,
                             final_error_rad=None if error else .001,
                             setup_s=2 if i else 4))
    return dict(batch, status="completed", attempts=len(rows), elapsed_s=elapsed, steady_s=elapsed), rows


class BenchmarkTests(unittest.TestCase):
    def test_only_warm_guests_count_as_resets(self):
        plans = bench.plan(config("lifecycle", "--episodes-per-worker", "3"), "test")
        for reuse in (False, True):
            batch, rows = data(next(p for p in plans if p["reuse"] == reuse))
            for row in rows[:2]:
                row.update(ports=[1234, 1235], boot_s=1.0)
            rows[2].update(ports=[1236, 1237], boot_s=1.5)
            metrics = summarize([batch], rows)["cells"][0]["metrics"]
            self.assertEqual(metrics["boot_s"]["n"], 2 if reuse else 3)
            self.assertEqual(rows[1]["boot_s"], 1.0)
            self.assertEqual(metrics["first_setup_s"]["n"], 2 if reuse else 3)
            if reuse:
                self.assertEqual(metrics["reset_s"]["n"], 1)
            else:
                self.assertIsNone(metrics["reset_s"])

    def test_concurrent_denominator(self):
        b = bench.plan(config("scaling", "--workers", "2", "--warmup", "0",
                              "--episodes-per-worker", "5"), "test")[0]
        result, rows = data(b, failures=[(1, 3)])
        summary = summarize([result], rows)
        c, = summary["cells"]
        self.assertEqual((c["valid"], c["attempts"], c["per_hour"]), (9, 10, 540))
        self.assertEqual(c["errors"], {"communication_fault": 1})
        self.assertTrue(c["metrics"]["setup_s"]["limited_p99"])
        self.assertEqual(c["metrics"]["first_setup_s"]["p50"], 4)
        self.assertEqual(c["metrics"]["reset_s"]["max"], 2)
        self.assertIsNone(summary["capacities"][0]["candidate"])
        with self.assertRaisesRegex(ValueError, "duplicate"):
            summarize([result], rows + [rows[1]])

    def test_matrix_and_aborted(self):
        plans = bench.plan(config("lifecycle", "--warmup", "1", "--repeats", "2"), "test")
        self.assertEqual(len(plans), 8)
        self.assertNotEqual(plans[0]["clock"], plans[4]["clock"])
        batches, rows = [], []
        for b in plans:
            result, records = data(b, failures=[(0, 0)])
            batches.append(result)
            rows.extend(records)
        batches[0].update(status="aborted", reason="stop requested")
        cells = summarize(batches, rows)["cells"]
        self.assertEqual({(c["reuse"], c["clock"]) for c in cells},
                         {(r, k) for r in [True, False] for k in ["wall", "sim"]})
        self.assertIsNone(cells[0]["per_hour"])
        self.assertEqual(cells[0]["incomplete"][0]["reason"], "stop requested")
        for c in cells:
            self.assertEqual((c["warmup_valid"], c["warmup"]), (0, 2))
            self.assertEqual((c["valid"], c["attempts"]), (12, 12))
            self.assertFalse(c["stable"])
        rows[0]["clock"] = "sim"
        with self.assertRaisesRegex(ValueError, "labels"):
            summarize(batches, rows)

    def test_sizing_rule_and_efficiency(self):
        plans = bench.plan(config("scaling", "--workers", "1", "2", "4", "8"), "test")
        batches, rows = [], []
        for b in plans:
            result, records = data(b, elapsed={1: 60, 2: 60, 4: 115, 8: 100}[b["workers"]])
            if b["workers"] == 8:
                # A publisher claiming success outside the tracking limit disqualifies the cell.
                records[-1]["final_error_rad"] = .005
            batches.append(result)
            rows.extend(records)
        summary = summarize(batches, rows)
        self.assertAlmostEqual(summary["cells"][1]["efficiency"], 1)
        cap, = summary["capacities"]
        self.assertEqual((cap["candidate"], cap["max_stable"], cap["max_tested"]), (2, 4, 8))

    def test_skips_and_missing_records(self):
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()), \
                patch.object(bench.benchmark_host, "preflight", return_value="low memory"), \
                patch.object(bench, "run_batch") as run:
            args = ["--backend", "mujoco", "--matrix", "lifecycle", "--repeats", "1", "--out", tmp]
            self.assertEqual(bench.main(args), 1)
            run.assert_not_called()
            out = Path(tmp)
            self.assertEqual((out / "episodes.jsonl").read_text(), "")
            self.assertIn("low memory", (out / "report.md").read_text())
            saved = json.loads((out / "summary.json").read_text())
            self.assertEqual(report(out, out / "again.md"), saved)
            (out / "batches.jsonl").write_text("")
            missing = report(out, out / "missing.md")["cells"]
            self.assertTrue(all(c["incomplete"][0]["status"] == "missing" for c in missing))
            with self.assertRaises(SystemExit):
                bench.main(args)

    def test_worker_records_exception_and_continues(self):
        args = config("scaling", "--workers", "2", "--episodes-per-worker", "2", "--warmup", "0")
        b = bench.plan(args, "test")[0]
        output = io.StringIO()
        plant = SimpleNamespace(close=lambda: None, version="fake", time=0)
        with tempfile.TemporaryDirectory() as tmp, patch.object(bench, "VMPool", _Pool), \
                patch.object(bench, "create_plant", return_value=plant), \
                patch.object(bench, "trajectory", side_effect=[RuntimeError("stale controller stream")] +
                             [{"final_error_rad": .001}] * 3):
            args.out = Path(tmp)
            result = bench.run_batch(b, args, output)
        self.assertEqual(result["status"], "completed")
        self.assertEqual(result["errors"], {"communication_fault": 1})
        rows = [json.loads(row) for row in output.getvalue().splitlines()]
        self.assertEqual(len({r["episode_id"] for r in rows}), 4)
        self.assertEqual(summarize([result], rows)["cells"][0]["valid"], 3)

    def test_kit_fast_shutdown_and_watchdog(self):
        args = bench.options(["--backend", "isaac", "--matrix", "scaling", "--workers", "2",
                              "--episodes-per-worker", "1", "--warmup", "0", "--shutdown-timeout-s", "1"])
        batch = bench.plan(args, "test")[0]
        with tempfile.TemporaryDirectory() as tmp, patch.object(bench, "_worker", _mock_kit):
            args.out = Path(tmp)
            for mode in ("normal", "early", "hang"):
                output = io.StringIO()
                b = bench.run_batch(dict(batch, mode=mode), args, output)
                self.assertEqual(b["status"], "completed" if mode == "normal" else "aborted")
                self.assertEqual(len(output.getvalue().splitlines()), 0 if mode == "early" else 2)
                if mode == "hang":
                    self.assertIn("watchdog timeout", b["reason"])

    def test_aborted_batch_probes_all_known_ports(self):
        args = config("scaling", "--workers", "1")
        plant = SimpleNamespace(close=lambda: None, version="fake", time=0)
        with tempfile.TemporaryDirectory() as tmp, patch.object(bench, "VMPool", _Pool), \
                patch.object(_Pool, "ports", (12001, 12002)), patch.object(bench.socket, "socket") as socket, \
                patch.object(bench, "create_plant", return_value=plant), \
                patch.object(bench, "trajectory", side_effect=RuntimeError("failed warmup")):
            args.out = Path(tmp)
            socket.return_value.__enter__.return_value.connect_ex.side_effect = [0, 1]
            result = bench.run_batch(bench.plan(args, "test")[0], args, io.StringIO())
        self.assertEqual(result["status"], "aborted")
        self.assertEqual(result["checked_ports"], [12001, 12002])
        self.assertEqual(result["open_ports"], [12001])

    def test_kit_startup_order_does_not_serialize_measurement(self):
        for order in ("serial", "parallel"):
            with self.subTest(order=order), tempfile.TemporaryDirectory() as tmp, \
                    patch.object(bench, "_worker", _mock_kit):
                args = bench.options(["--backend", "isaac", "--matrix", "scaling", "--workers", "2",
                                      "--episodes-per-worker", "1", "--warmup", "0", "--kit-startup", order])
                args.out, args.render = Path(tmp), True  # fake the camera independently of workload
                batch = dict(bench.plan(args, "test")[0], mode="overlap")
                output = io.StringIO()
                result = bench.run_batch(batch, args, output)
                self.assertEqual(result["status"], "completed", result["reason"])
                self.assertEqual(result["errors"], {})
                first, second = result["processes"]
                self.assertEqual(first["ready_at"] <= second["launched_at"], order == "serial")
                processes = result["processes"]
                for i, worker in enumerate(processes):
                    self.assertGreaterEqual(worker["ready_at"], float((args.out / f"camera-{i}").read_text()))
                    self.assertAlmostEqual(worker["startup_s"], worker["ready_at"] - worker["launched_at"])
                self.assertGreaterEqual(min(s["start"] for s in processes), max(s["ready_at"] for s in processes))
                measured = [json.loads(line) for line in output.getvalue().splitlines()]
                metrics = summarize([result], measured)["cells"][0]["metrics"]
                self.assertEqual(metrics["worker_startup_s"]["n"], 2)
                self.assertAlmostEqual(metrics["all_ready_s"]["max"],
                                       max(s["ready_at"] for s in processes) - first["launched_at"])

    def test_kit_startup_crash_and_timeout_abort_waiting_peer(self):
        args = bench.options(["--backend", "isaac", "--matrix", "scaling", "--workers", "3",
                              "--startup-timeout-s", "2", "--shutdown-timeout-s", "1"])
        self.assertEqual(args.kit_startup, "serial")
        with tempfile.TemporaryDirectory() as tmp, patch.object(bench, "_worker", _mock_kit):
            args.out = Path(tmp)
            for mode, expected in (("late_exit", "early_exit"), ("startup_hang", "timeout")):
                result = bench.run_batch(dict(bench.plan(args, "test")[0], mode=mode), args, io.StringIO())
                self.assertEqual((result["status"], result["attempts"], result["boots"]), ("aborted", 0, 0))
                first, fault, last = result["processes"]
                self.assertEqual(first["startup_status"], "ready")
                self.assertEqual(fault["startup_status"], expected)
                self.assertIsNotNone(fault["exitcode"])
                self.assertEqual(last["startup_status"], "not_started")
                self.assertNotIn("start", first)


if __name__ == "__main__":
    unittest.main()
