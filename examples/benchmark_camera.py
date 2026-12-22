"""RGB scheduling and wait-phase jitter diagnostics for the Arm benchmark."""

from concurrent.futures import Future
import time

import numpy as np

from tron2_sim.camera import MuJoCoCamera


def _validate(frame):
    if np.shape(frame) not in ((240, 320, 3), (240, 320, 4)):
        raise RuntimeError(f"missing RGB camera frame, got {np.shape(frame)}")


def prepare_camera(plant, backend, cleanup, *, inline=False, process=False):
    """Prepare and warm up on the render owner before the worker rendezvous."""
    if backend == "mujoco" and not inline:
        camera = cleanup.enter_context(MuJoCoCamera(plant.model, process=process))

        def capture():
            return camera.try_capture(plant.data)
    else:
        if backend == "isaac":
            from isaacsim.sensors.camera import Camera
            camera = Camera(prim_path="/World/BenchmarkCamera", resolution=(320, 240),
                            position=np.array([0., 0., 2.5]),
                            orientation=np.array([.70710678, 0., .70710678, 0.]))
            camera.initialize()

            def read():
                # Kit and World must stay on the simulation thread.
                plant.world.render()
                return camera.get_rgba()
        else:
            import mujoco
            camera = mujoco.Renderer(plant.model, height=240, width=320)
            cleanup.callback(camera.close)

            def read():
                camera.update_scene(plant.data)
                return camera.render()

        def capture():
            future = Future()
            future.set_result(read())
            return future

    for _ in range(5):
        frame = capture().result()
    _validate(frame)
    return capture


def wait_with_feedback(env, row, capture, wait, timeout):
    """Never block feedback on an outstanding readback or carry it into the next lease."""
    env.runtime.hold()
    begin = env.runtime.snapshot()
    initial = np.asarray(begin.q[:14])
    drift = 0.
    start = last_tick = next_render = time.monotonic()
    ticks, submissions, latencies = [], [], []
    pending = None
    skipped = 0
    try:
        while time.monotonic() < start + wait or pending is not None:
            try:
                env.loop.tick()
            finally:
                tick = time.monotonic()
                ticks.append((tick - last_tick) * 1000)
            last_tick = tick
            drift = max(drift, float(np.max(np.abs(env.runtime.snapshot().q[:14] - initial))))
            if pending is not None:
                if pending.done():
                    _validate(pending.result())
                    latencies.append((tick - requested) * 1000)
                    pending = None
                elif tick - requested > timeout:
                    raise TimeoutError("camera readback exceeded budget")
            if capture is not None and next_render <= tick < start + wait:
                # Advance to the next future slot even if the camera is busy.
                overdue = int((tick - next_render) / .1)
                skipped += overdue
                next_render += (overdue + 1) * .1
                if pending is not None:
                    skipped += 1
                    continue
                requested = time.monotonic()
                pending = capture()
                submissions.append((time.monotonic() - requested) * 1000)
                if pending is None:
                    raise RuntimeError("camera still busy at frame submission")
    finally:
        row.update(wait_target_s=wait, rendered_frames=len(latencies), skipped_frames=skipped,
                   render_submit_max_ms=max(submissions, default=None),
                   render_observed_p95_ms=float(np.percentile(latencies, 95)) if latencies else None,
                   wait_tick_p95_ms=float(np.percentile(ticks, 95)) if ticks else None,
                   wait_tick_max_ms=max(ticks, default=None))
    frame = env.runtime.snapshot()
    row.update(wait_wall_s=time.monotonic() - start, wait_sim_s=frame.sim_time_s - begin.sim_time_s,
               wait_rx=frame.command_seq - begin.command_seq, hold_drift_rad=drift)
    if capture is not None and not latencies:
        raise RuntimeError("no camera frame completed during wait")
    if frame.episode_id != begin.episode_id or row["wait_sim_s"] <= 0 or row["wait_rx"] <= 0:
        raise RuntimeError("stale controller stream during wait")
    if drift > .01:
        raise RuntimeError("tracking error during wait")
    return start, begin, frame
