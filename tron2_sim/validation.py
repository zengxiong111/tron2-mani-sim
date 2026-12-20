"""Reproduce the V2.8.7 MoveJ and plant-only perturbation acceptance checks."""

from concurrent.futures import ThreadPoolExecutor
import csv
import json
from pathlib import Path
import time

import numpy as np

from .protocol import NAMES
from .runner import SimulationLoop


TARGET = np.array([0, 0, 0, -0.22, 0, 0, 0, 0, 0, 0, -0.19, 0, 0, 0])
ELBOWS = [3, 10]


def perturbation(steps):
    external = np.zeros(16)
    if 250 <= steps < 550:
        external[3] = 8.0
    return external


def run_validation(plant, bridge, controller, outdir, probe=False):
    outdir = Path(outdir)
    outdir.mkdir(exist_ok=True, parents=True)
    loop = SimulationLoop(plant, bridge)
    rows = []
    hit = None
    end_reason = "time_limit"
    future = None
    t0 = time.monotonic()

    def send_goal():
        controller.wait_ready()
        response = controller.move_j(TARGET, duration=2.0)
        print("MoveJ response:", response, flush=True)
        return response

    with ThreadPoolExecutor(max_workers=1) as executor:
        while time.monotonic() - t0 < 60:
            feedback = loop.tick(perturbation if probe else None)
            command = feedback.command
            if command is None:
                continue
            if future is None and plant.time >= 1.05:
                future = executor.submit(send_goal)
            if future is not None and future.done():
                future.result()
            if not rows:
                print("First measured-pose hold:", *command.positions[ELBOWS], flush=True)
            state = plant.state()
            q = np.asarray(state.positions)
            external = 8.0 if probe and 250 < loop.steps <= 550 else 0.0
            rows.append([
                time.monotonic() - loop.first_wall, plant.time, bridge.sequence, command.sequence,
                feedback.receive_count, feedback.reply_ms, *command.positions[:14], *q[:14],
                feedback.pose_count, *feedback.left_ee_xyz, *feedback.right_ee_xyz,
                external, command.feedforward[3], command.kp[3], command.kd[3],
            ])
            if len(rows) % 250 == 1:
                print(f"sim {plant.time:.3f}s L={q[3]:.4f} R={q[10]:.4f}", flush=True)
            if np.max(np.abs(command.positions[ELBOWS] - TARGET[ELBOWS])) < 0.0002:
                if hit is None:
                    hit = plant.time
                if plant.time - hit > 1.15:
                    end_reason = "settled_window"
                    break
        if future is None:
            raise RuntimeError("failed to submit MoveJ")
        response = future.result()

    if len(rows) < 2:
        raise RuntimeError("no active controller command stream")
    with (outdir / "trace.csv").open("w", newline="") as file:
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow([
            "host_s", "sim_s", "state_seq", "cmd_seq", "mros_rx", "reply_ms",
            *[f"{key}_{name}" for key in ("target", "actual") for name in NAMES[:14]],
            "arm_pose_seq", "arm_xL_m", "arm_yL_m", "arm_zL_m",
            "arm_xR_m", "arm_yR_m", "arm_zR_m", "elbow_L_external_Nm",
            "elbow_L_ff_Nm", "elbow_L_kp", "elbow_L_kd",
        ])
        writer.writerows(rows)

    m = np.asarray(rows)
    ref = m[:, 6:20]
    q = m[:, 20:34]
    settled = m[:, 1] > plant.time - 0.2
    settled_error = float(np.max(np.abs(q[settled] - ref[settled])))
    ok = (
        end_reason == "settled_window"
        and len(rows) > 80
        and np.max(np.abs(ref[0, ELBOWS] - [-0.065, -0.05])) < 0.002
        and np.max(np.abs(ref[-1] - TARGET)) < 0.002
        and settled_error < 0.03
        and np.min(np.ptp(q[:, ELBOWS], axis=0)) > 0.09
    )
    checks = {}
    if probe:
        base = (m[:, 1] > 0.05) & (m[:, 1] < 0.24) & (m[:, 34] > 0)
        during = (m[:, 1] > 0.31) & (m[:, 1] < 0.65) & (m[:, 34] > 0)
        recovery = (m[:, 1] > 0.8) & (m[:, 1] < 0.97) & (m[:, 34] > 0)
        if min(map(np.count_nonzero, (base, during, recovery))) >= 2:
            center = np.median(m[base, 35:41], axis=0)
            diff = m[:, 35:41] - center
            left = np.linalg.norm(diff[:, :3], axis=1)
            right = np.linalg.norm(diff[:, 3:], axis=1)
            drift = float(np.max(np.abs(ref[m[:, 1] < 0.97, 3] - ref[0, 3])))
            shift = float(np.max(np.abs(q[during, 3] - np.median(q[base, 3]))))
            delta = float(np.max(left[during]))
            ret = float(np.median(left[recovery]))
            checks = dict(
                external_torque_Nm=8.0, start_sim_s=0.25, end_sim_s=0.55,
                hold_ref_drift_rad=drift, sim_elbow_excursion_rad=shift,
                arm_left_ee_peak_m=delta, arm_right_ee_peak_m=float(np.max(right[during])),
                arm_left_ee_recovery_m=ret,
                passed=bool(delta > 0.001 and shift > 0.004 and drift < 0.0001 and ret < 0.5 * delta),
            )
        else:
            checks = dict(passed=False, reason="insufficient ARM pose records in hold")
        ok = ok and checks["passed"]
    result = dict(
        firmware="2.8.7", model="DACH_TRON2A", engine=plant.engine, version=plant.version,
        samples=len(rows), steps=loop.steps, elapsed_s=float(m[-1, 0]), sim_s=plant.time,
        init_ref_rad=ref[0, ELBOWS].tolist(), final_ref_rad=ref[-1, ELBOWS].tolist(),
        final_elbows_rad=q[-1, ELBOWS].tolist(),
        end_absolute_error_rad=np.abs(q[-1, ELBOWS] - ref[-1, ELBOWS]).tolist(),
        final_14_joint_max_abs_err_rad=float(np.max(np.abs(q[-1] - ref[-1]))),
        settled_14_joint_max_abs_err_rad=settled_error,
        max_abs_tracking_error_elbow_rad=np.max(np.abs(ref[:, ELBOWS] - q[:, ELBOWS]), axis=0).tolist(),
        observed_new_cmd_hz=float((len(set(m[:, 4])) - 1) / max(m[-1, 0], 1e-6)),
        pose_samples_seen=int(m[-1, 34]), perturbation_test=checks,
        peak_move_tracking_error_rad=np.max(
            np.abs(ref[m[:, 1] > 1.0] - q[m[:, 1] > 1.0]), axis=0, initial=0
        ).tolist(),
        unique_commands=len(set(m[:, 4])),
        reply_p50_p95_p99_ms=np.percentile(m[:, 5], [50, 95, 99]).tolist(),
        end_reason=end_reason, warning_count=plant.warning_count,
        movej_response=response, pass_functional=bool(ok),
    )
    (outdir / "metrics.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2), flush=True)
    if not ok:
        raise RuntimeError("functional demonstration did not pass")
    return result
