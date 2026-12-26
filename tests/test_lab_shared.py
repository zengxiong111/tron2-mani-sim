"""Verify isolation checks with NumPy and optional Torch. No Kit or QEMU."""

import unittest
from importlib.util import find_spec
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from examples.shared_world_benchmark import TensorScene, loopback_pool
from examples.verify_isaac_lab_shared import _can_retry, _check_episodes, _run
from tron2_sim import NAMES, ResetSpec
from tron2_sim.backends.lab_model import FINGERS
from tron2_sim.backends.lab_shared import LabRows, check_bases, verify_reset
from tron2_sim.client import ControllerFault
from tron2_sim.embedded import EmbeddedSession
from tron2_sim.shared_world import SharedWorld


class VerificationTests(unittest.TestCase):
    def test_handshake_retry_excludes_active_episodes_and_other_errors(self):
        row = {
            "state": "fault",
            "generation": 1,
            "episode_id": None,
            "steps": 0,
            "error": "ControllerFault: stale controller stream: reply_timeout, rx=5, reply_ms=300",
        }
        self.assertTrue(_can_retry(row))
        for field, value in (
            ("generation", 2),
            ("episode_id", 15),
            ("steps", 1),
            ("state", "starting"),
            ("error", "ControllerFault: stale motor command"),
        ):
            with self.subTest(field=field):
                self.assertFalse(_can_retry({**row, field: value}))

    def test_state_targets_and_independent_physics_readback(self):
        fields = (
            "joint_pos",
            "joint_vel",
            "joint_pos_target",
            "joint_vel_target",
            "joint_effort_target",
            "physx_q",
            "physx_dq",
        )
        before = {k: np.arange(12.0).reshape(3, 4) for k in fields}
        after = {k: a.copy() for k, a in before.items()}
        q = np.array([0.01, -0.08, 0.0, 0.0])
        for key in fields:
            after[key][1] = q if key in ("joint_pos", "physx_q") else 0.0
        self.assertEqual(verify_reset(before, after, 1, q), dict.fromkeys(fields, 0.0))
        for key in fields:
            for row in range(3):
                corrupted = {k: a.copy() for k, a in after.items()}
                corrupted[key][row, 0] += 0.001
                with (
                    self.subTest(key=key, row=row),
                    self.assertRaisesRegex(RuntimeError, key),
                ):
                    verify_reset(before, corrupted, 1, q)
        with self.assertRaisesRegex(RuntimeError, "no measurable change"):
            verify_reset(after, after, 1, q)
        with self.assertRaisesRegex(RuntimeError, "incomplete"):
            verify_reset(before, {}, 1, q)

    def test_overlapping_anchors_fail(self):
        roots = np.array([[0.0, 0.0, 0.0], [3.0, 0.0, 0.0], [0.0, 3.0, 0.0]])
        self.assertEqual(check_bases(roots, 3), 3.0)
        for pos in ([0.0, 0.0, np.nan], [3.0, 0.0, 0.0], [2.99, 0.0, 0.0]):
            roots[0] = pos
            with self.assertRaises(RuntimeError):
                check_bases(roots, 3)

    def test_shared_controller_generations_and_liveness(self):
        before = {
            i: {
                "state": "ready",
                "episode_id": 10 + i,
                "generation": 1,
                "steps": 40,
                "exchanges": 15,
                "command_age_ms": 12.0,
            }
            for i in range(4)
        }
        after = {i: dict(v, steps=80, exchanges=30) for i, v in before.items()}
        after[2].update(episode_id=22, generation=2, steps=4, exchanges=3)
        _check_episodes(before, after, 2, 40)
        for row, change in (
            (2, {"episode_id": 12}),
            (2, {"generation": 1}),
            (1, {"exchanges": 15}),
            (1, {"steps": 79}),
            (1, {"episode_id": 10}),
            (0, {"command_age_ms": 250.1}),
        ):
            with self.subTest(row=row, change=change), self.assertRaises(RuntimeError):
                _check_episodes(
                    before, {**after, row: dict(after[row], **change)}, 2, 40
                )


class LabDouble(TensorScene):
    """Drive the same code as the runtime test exercising a full-rank tensor."""

    joint_names = (*NAMES[:7], FINGERS[0], *NAMES[7:14], FINGERS[1], *NAMES[14:])

    def __init__(self, count):
        import torch

        super().__init__(count)
        self.current_time_step_index = 51
        self.data.joint_pos_target = torch.zeros_like(self.data.joint_pos)
        self.data.joint_vel_target = torch.zeros_like(self.data.joint_pos)
        self.data.root_pos_w = torch.zeros((count, 3))
        self.data.root_pos_w[:, 0] = torch.arange(count) * 3
        self.root_physx_view = SimpleNamespace(
            get_dof_positions=lambda: self.data.joint_pos,
            get_dof_velocities=lambda: self.data.joint_vel,
        )
        self.cleared = []

    def reset(self, *, env_ids):
        self.cleared.extend(env_ids.tolist())

    def set_joint_position_target(self, target, *, joint_ids=slice(None), env_ids):
        self.data.joint_pos_target[
            env_ids[:, None] if not isinstance(joint_ids, slice) else env_ids, joint_ids
        ] = target

    def set_joint_velocity_target(self, target, *, env_ids):
        self.data.joint_vel_target[env_ids] = target

    def set_joint_effort_target(self, tau, *, joint_ids=None, env_ids):
        if joint_ids is None:
            self.data.joint_effort_target[env_ids] = tau
        else:
            super().set_joint_effort_target(tau, joint_ids=joint_ids, env_ids=env_ids)

    def write_data_to_sim(self):
        self.data.applied_torque.copy_(self.data.joint_effort_target)

    def step(self, *, render):
        self.data.joint_vel += self.data.applied_torque * 0.001 / 20.0
        self.data.joint_pos += self.data.joint_vel * 0.001
        self.current_time_step_index += 1

    def update(self, dt):
        self.data._sim_timestamp += dt


@unittest.skipUnless(find_spec("torch"), "uses Torch buffers")
class LabRowTests(unittest.TestCase):
    def test_single_handshake_retry_is_recorded_and_bounded(self):
        activate = EmbeddedSession._activate_shared
        for limit in (1, 2):
            calls = []

            def delayed(lease, state, spec, calls=calls, limit=limit):
                if lease.plant.env_ids == (0,) and len(calls) < limit:
                    calls.append(1)
                    raise ControllerFault(
                        "stale controller stream: reply_timeout, rx=1, reply_ms=300"
                    )
                return activate(lease, state, spec)

            host, log = LabDouble(2), {}
            rows = LabRows(host.adapter)
            args = SimpleNamespace(
                steps=40, reset_env=1, inject_timeout=False, retry_handshake=True
            )
            with (
                self.subTest(limit=limit),
                loopback_pool(2) as (pool, _),
                patch.object(EmbeddedSession, "_activate_shared", delayed),
                SharedWorld(pool, host.adapter, clear_cache=rows.clear) as world,
            ):
                if limit == 1:
                    _run(host, host, rows, args, log, world)
                    self.assertEqual(log["before_reset"][0]["generation"], 2)
                    self.assertEqual(log["before_reset"][1]["generation"], 1)
                    self.assertTrue(log["reset_isolated"])
                else:
                    with self.assertRaisesRegex(RuntimeError, "reply_timeout"):
                        _run(host, host, rows, args, log, world)
                self.assertEqual(len(log["handshake_retries"]), 1)
                self.assertEqual(log["handshake_retries"][0]["failed_ids"], [0])

    def test_selective_reset_for_all_sizes(self):
        for size in (4, 8, 16):
            with self.subTest(count=size):
                host = LabDouble(size)
                log = {}
                _run(
                    host,
                    host,
                    LabRows(host.adapter),
                    SimpleNamespace(steps=20, reset_env=size - 1),
                    log,
                    None,
                )
                self.assertEqual(log["host_steps"], 40)
                self.assertEqual(log["flushes"], 40)
                self.assertEqual(host.cleared, list(range(size)) + [size - 1])
                self.assertTrue(log["reset_isolated"])

    def test_invalid_reset_cannot_clear_valid_targets(self):
        host = LabDouble(4)
        rows = LabRows(host.adapter)
        with self.assertRaises(ValueError):
            rows.reset(4, ResetSpec([0.0] * 14))
        with self.assertRaises(ValueError):
            rows.reset(0, ResetSpec([50.0] * 14))
        self.assertEqual(host.cleared, [])

    def test_one_motor_exchange_timeout_and_rejoin(self):
        host, log = LabDouble(2), {}
        rows = LabRows(host.adapter)
        args = SimpleNamespace(steps=40, reset_env=0, inject_timeout=True)
        with (
            loopback_pool(2) as (pool, _),
            SharedWorld(
                pool, host.adapter, clear_cache=rows.clear, exchange_timeout_s=0.05
            ) as world,
        ):
            _run(host, host, rows, args, log, world)
        self.assertTrue(log["reset_isolated"])
        self.assertEqual(log["host_steps"], log["flushes"])
        self.assertEqual(log["fault"][0]["state"], "fault")
        self.assertEqual(log["after_recovery"][0]["generation"], 3)
        self.assertEqual(log["after_recovery"][1]["generation"], 1)
