"""One DACH articulation batch in one Isaac Lab physics context.

All writes must take place between physics steps on the simulation thread.
No implicit simulation reset, pause or physics step is performed by a row reset.
"""

from __future__ import annotations

import math

import numpy as np

from .lab_model import ANCHOR, FINGERS, import_dach


def make_scene(app, source, names, effort, count):
    """Populate distinct fixed bases. The final regex binds one batched PhysX view."""
    import omni.usd
    from isaaclab.actuators import ImplicitActuatorCfg
    from isaaclab.assets import Articulation, ArticulationCfg
    from isaaclab.scene import InteractiveScene, InteractiveSceneCfg
    from isaacsim.core.utils.extensions import enable_extension
    from pxr import UsdGeom

    enable_extension("isaacsim.asset.importer.mjcf")
    app.update()
    spacing = 3.0
    scene = InteractiveScene(
        InteractiveSceneCfg(
            num_envs=count, env_spacing=spacing, replicate_physics=False
        )
    )
    stage = omni.usd.get_context().get_stage()
    width = math.ceil(math.sqrt(count))
    # Each MJCF fixed joint is anchored to the world. Place the world side
    # explicitly rather than relying on an inherited parent translation.
    for index in range(count):
        root = f"/World/DachRow_{index:03d}"
        UsdGeom.Xform.Define(stage, root)
        pos = (spacing * (index % width), spacing * (index // width), 0.0)
        import_dach(source, root + "/Robot", pos, (1.0, 0.0, 0.0, 0.0))
    drives = {
        "controller": ImplicitActuatorCfg(
            joint_names_expr=list(names),
            stiffness=0.0,
            damping=0.0,
            effort_limit_sim=dict(zip(names, abs(effort).max(axis=1).tolist())),
        ),
        "fingers": ImplicitActuatorCfg(
            joint_names_expr=list(FINGERS),
            stiffness=4.0,
            damping=0.2,
            effort_limit_sim=1.0,
        ),
    }
    scene.articulations["robot"] = Articulation(
        ArticulationCfg(
            prim_path="/World/DachRow_.*/Robot",
            articulation_root_prim_path=ANCHOR,
            spawn=None,
            actuators=drives,
        )
    )
    return scene


def check_bases(positions, count):
    positions = np.asarray(positions)
    if positions.shape != (count, 3) or not np.isfinite(positions).all() or count < 2:
        raise RuntimeError("expected distinct measured base positions")
    distances = np.linalg.norm(positions[:, None] - positions[None, :], axis=-1)
    spacing = float(distances[np.triu_indices(count, 1)].min())
    if spacing < 2.9:
        raise RuntimeError("DACH bases overlap or spacing is too small")
    return spacing


class LabRows:
    """Restore a fixed-base arm and its two host-owned finger drives by row.

    Use clear() as SharedWorld's clear_cache hook, then let the shared lease
    write the arm initial state. In a physics-only test use reset() directly.
    """

    def __init__(self, adapter):
        self.adapter = adapter
        self.robot = adapter.articulation
        self.fingers = [self.robot.joint_names.index(k) for k in FINGERS]
        if set(self.fingers).union(adapter.indices.tolist()) != set(
            range(len(self.robot.joint_names))
        ):
            raise ValueError("expected DACH arm, head and finger joints only")

    def clear(self, i):
        import torch

        self.adapter.for_env(i)  # reject unbound IDs before any write
        robot = self.robot
        zeros = robot.data.joint_pos.new_zeros((1, len(robot.joint_names)))
        env = torch.tensor([i], device=zeros.device)
        ids = torch.tensor(self.fingers, device=zeros.device)
        robot.reset(env_ids=env)
        robot.write_joint_state_to_sim(
            zeros[:, :2], zeros[:, :2], joint_ids=ids, env_ids=env
        )
        robot.set_joint_position_target(zeros, env_ids=env)
        robot.set_joint_velocity_target(zeros, env_ids=env)
        robot.set_joint_effort_target(zeros, env_ids=env)

    def reset(self, i, spec):
        row = self.adapter.for_env(i)
        row.validate_initial(spec)
        self.clear(i)
        row.set_initial_state(spec)

    def target_fingers(self, targets):
        import torch

        data = self.robot.data
        ids = torch.tensor(self.fingers, device=data.joint_pos.device)
        env = torch.tensor(self.adapter.env_ids, device=data.joint_pos.device)
        self.robot.set_joint_position_target(
            data.joint_pos.new_tensor(targets), joint_ids=ids, env_ids=env
        )

    def snapshot(self):
        """Copy independent simulator readbacks in addition to Lab's staged buffers."""
        data = self.robot.data
        physx = self.robot.root_physx_view
        fields = {
            key: getattr(data, key)
            for key in (
                "joint_pos",
                "joint_vel",
                "joint_pos_target",
                "joint_vel_target",
                "joint_effort_target",
            )
        }
        fields.update(
            physx_q=physx.get_dof_positions(), physx_dq=physx.get_dof_velocities()
        )
        return {k: v.detach().cpu().numpy().copy() for k, v in fields.items()}


def verify_reset(before, after, index, expected):
    """Refuse a global reset, stale servo targets or state changes on another row."""
    expected = np.asarray(expected)
    fields = {
        "joint_pos",
        "joint_vel",
        "joint_pos_target",
        "joint_vel_target",
        "joint_effort_target",
        "physx_q",
        "physx_dq",
    }
    if set(before) != fields or set(after) != fields:
        raise RuntimeError("incomplete reset snapshot")
    shape = before["physx_q"].shape
    if (
        len(shape) != 2
        or shape[0] < 2
        or not 0 <= index < shape[0]
        or expected.shape != shape[1:]
    ):
        raise RuntimeError("invalid reset dimensions")
    peers = np.arange(shape[0]) != index
    errors = {}
    for name, old in before.items():
        new = after[name]
        if (
            old.shape != shape
            or new.shape != shape
            or not np.isfinite([old, new]).all()
        ):
            raise RuntimeError(f"invalid values for {name}")
        errors[name] = float(np.max(abs(new[peers] - old[peers])))
        if errors[name] != 0:
            raise RuntimeError(f"peer {name} changed during reset")
        target = (
            expected if name in ("joint_pos", "physx_q") else np.zeros_like(expected)
        )
        if not np.allclose(new[index], target, rtol=0, atol=1e-6):
            raise RuntimeError(f"row did not reset {name}")
    if np.max(abs(before["physx_q"][index] - expected)) < 0.01:
        raise RuntimeError("no measurable change of the selected arm")
    return errors
