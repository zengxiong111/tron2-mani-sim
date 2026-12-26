"""One host-owned Isaac Lab episode in an initialized simulation.

Use a TRON2 scene with physics dt=0.001, decimation=1, a single shared
SimulationContext and zero-gain implicit drives on the controller joints.
Disable any other action manager for those joints. Call this function from
the physics thread in place of the usual environment stepping loop.

    robot = scene["robot"]
    adapter = IsaacLabAdapter(
        robot, env_ids=[env_id], dt=sim.get_physics_dt(),
        joint_limits=position_pairs, effort_limits=torque_pairs,
        clock=lambda: sim.current_time_step_index * sim.get_physics_dt(),
    )
    with VMPool() as pool:
        log = run_episode(pool, sim, scene, adapter, steps=1200,
                          initial=initial, action=submit_if_ready,
                          observe=record, gripper_joint_ids=finger_ids,
                          gripper_positions=desired_finger_positions)

The host creates the scene, chooses the asset, restores the task state and
owns shutdown. Use this example with one active controller in the world.
"""

import math
import time

from tron2_sim import VMPool
from tron2_sim.adapters import IsaacLabAdapter
from tron2_sim.timing import HostTiming


def run_episode(pool: VMPool, sim, scene, adapter: IsaacLabAdapter, *, steps, initial=None,
                timing=HostTiming(), action=None, observe=None, gripper_joint_ids=(),
                gripper_positions=None):
    """Drive one adapter row. All callbacks must return promptly.

    action(runtime, frame) may submit a motion at each policy tick starting at
    step zero. Servo publication stays with the runtime. observe(frame) runs
    after scene.update and may return an exposure time in simulation seconds.
    gripper_positions(frame) returns one position per host finger DOF.
    """
    import torch

    if type(steps) is not int or steps <= 0 or len(adapter.env_ids) != 1:
        raise ValueError("expected positive steps and one adapter row")
    if not math.isclose(sim.get_physics_dt(), timing.dt, rel_tol=0, abs_tol=1e-10):
        raise ValueError("Isaac Lab physics must run at 1 ms")
    robot = adapter.articulation
    device = robot.data.joint_pos.device
    joints = torch.as_tensor(gripper_joint_ids, device=device)
    if (joints.ndim != 1 or bool(joints.numel()) != (gripper_positions is not None)
            or (joints.numel() and joints.dtype not in (torch.int32, torch.int64))):
        raise ValueError("provide both integer gripper_joint_ids and gripper_positions")
    fingers = joints.tolist()
    if (len(set(fingers)) != len(fingers) or set(fingers).intersection(adapter.indices)
            or any(i < 0 or i >= len(robot.joint_names) for i in fingers)):
        raise ValueError("expected distinct, independently controlled gripper joints")
    env = torch.tensor(adapter.env_ids, device=device)
    start_step = sim.current_time_step_index
    log = dict(start_step=start_step, actions=[], renders=[], observations=[])
    with pool.attach(adapter) as session:
        session.begin_episode(initial=initial)
        try:
            frame = session.runtime.snapshot()
            start = time.monotonic()
            for k in range(steps):
                if action is not None and timing.due(k):
                    action(session.runtime, frame)
                    log["actions"].append(k)
                if sim.current_time_step_index != start_step + k:
                    raise RuntimeError("host advanced outside the physics loop")
                session.before_step(sim_time_s=sim.current_time_step_index * timing.dt)
                if fingers:
                    target = torch.as_tensor(gripper_positions(frame), device=device,
                                             dtype=robot.data.joint_pos.dtype)
                    if target.shape != (len(fingers),) or not torch.isfinite(target).all():
                        raise ValueError("invalid finger positions")
                    robot.set_joint_position_target(target[None], joint_ids=joints, env_ids=env)
                adapter.verify_efforts()
                scene.write_data_to_sim()
                sim.step(render=False)
                if timing.due(k + 1, render=True):
                    sim.render()
                    log["renders"].append(k + 1)
                scene.update(timing.dt)
                frame = session.after_step(sim_time_s=sim.current_time_step_index * timing.dt)
                if observe is not None and timing.due(k + 1):
                    exposure = observe(frame)
                    log["observations"].append(dict(step_id=frame.step_id, sim_time_s=frame.sim_time_s,
                                                    host_ns=frame.host_rx_ns, capture_time_s=exposure))
                if timing.mode == "realtime":
                    delay = frame.sim_time_s - (time.monotonic() - start)
                    if delay > 0:
                        time.sleep(delay)
            log.update(final=frame.to_dict(), health=session.runtime.health().to_dict(),
                       wall_s=time.monotonic() - start, sim_s=frame.sim_time_s)
            return log
        finally:
            session.end_episode()
