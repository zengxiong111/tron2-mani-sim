"""Exercise the Lab 2.x buffer contract with CPU tensors, without starting Kit."""

from importlib.util import find_spec
from types import SimpleNamespace
import unittest

import numpy as np

from tron2_sim import NAMES, ResetSpec
from tron2_sim.adapters import IsaacLabAdapter
from tron2_sim.timing import HostTiming
from examples.embedded_isaac_lab import run_episode

if find_spec("torch"):
    import torch

if __package__:
    from .test_embedded import guests
else:
    from test_embedded import guests


class Articulation:
    is_initialized = True
    num_instances = 3

    def __init__(self, *, head=True):
        self.joint_names = (*NAMES[:7], "finger_l", *NAMES[7:14], "finger_r")
        if head:
            self.joint_names += NAMES[14:][::-1]
        fingers = ("finger_l", "finger_r")
        controlled = tuple(name for name in self.joint_names if name not in fingers)
        self.actuators = {
            "motor": SimpleNamespace(joint_names=controlled, is_implicit_model=True),
            "grip": SimpleNamespace(joint_names=fingers, is_implicit_model=False),
        }
        self.data = d = SimpleNamespace(_sim_timestamp=0.)
        self.steps = self.writes = self.resets = 0
        shape = (self.num_instances, len(self.joint_names))
        d.joint_pos = torch.arange(np.prod(shape), dtype=torch.float32).reshape(shape) * 0.01
        d.joint_vel = torch.zeros(shape)
        d.joint_acc = torch.zeros(shape)
        d.applied_torque = torch.ones(shape)
        d.joint_effort_target = torch.full(shape, 3.0)
        d.joint_pos_target = torch.zeros(shape)
        d.joint_pos_limits = torch.tensor([-2., 1.]).expand(*shape, 2).clone()
        d.joint_effort_limits = torch.full(shape, 18.)
        d.joint_vel_limits = torch.full(shape, 6.)
        d.joint_stiffness = torch.zeros(shape)
        d.joint_stiffness[:, [7, 15]] = 100.
        d.joint_damping = torch.zeros(shape)

    def set_joint_effort_target(self, target, *, joint_ids, env_ids):
        self.data.joint_effort_target[env_ids[:, None], joint_ids] = target
        self.writes += 1

    def set_joint_position_target(self, target, *, joint_ids, env_ids):
        self.data.joint_pos_target[env_ids[:, None], joint_ids] = target

    def write_joint_state_to_sim(self, position, velocity, *, joint_ids, env_ids):
        self.data.joint_pos[env_ids[:, None], joint_ids] = position
        self.data.joint_vel[env_ids[:, None], joint_ids] = velocity
        self.data.joint_acc[env_ids[:, None], joint_ids] = 0
        self.resets += 1

    def flush_and_step(self):
        self.steps += 1
        d = self.data
        d.applied_torque.copy_(d.joint_effort_target)
        d.joint_acc.copy_(d.applied_torque)
        d.joint_vel += d.joint_acc * 0.001
        d.joint_pos += d.joint_vel * 0.001
        d._sim_timestamp += 0.001


class LabHost:
    """Stand in for the scene and SimulationContext, checking call order."""

    def __init__(self, robot):
        self.robot = robot
        self.current_time_step_index = 12000
        self.rendered = []
        self.phase = "updated"

    def get_physics_dt(self):
        return 0.001

    def write_data_to_sim(self):
        assert self.phase == "updated"
        self.phase = "flushed"

    def step(self, *, render):
        assert self.phase == "flushed" and not render
        self.robot.flush_and_step()
        self.current_time_step_index += 1
        self.phase = "stepped"

    def render(self):
        assert self.phase == "stepped"
        self.rendered.append(self.robot.steps)

    def update(self, dt):
        assert self.phase == "stepped" and dt == self.get_physics_dt()
        self.phase = "updated"


def bind(robot, env_ids=(2, 0), *, dt=0.001, **kwargs):
    n = 14 if "fixed_head" in kwargs else 16
    return IsaacLabAdapter(robot, env_ids=env_ids, dt=dt, joint_limits=np.tile([-1.5, 1.5], (n, 1)),
                           effort_limits=torch.full((n,), 20.), **kwargs)


@unittest.skipUnless(find_spec("torch"), "requires PyTorch for Isaac Lab tensors")
class LabTests(unittest.TestCase):
    def test_batch_mapping_signed_feedback_and_isolation(self):
        robot = Articulation()
        d = robot.data
        indices = [robot.joint_names.index(name) for name in NAMES]
        signs = np.tile([1, -1], 8)
        d.joint_effort_limits[0, 1] = 17.
        adapter = bind(robot, torch.tensor([2, 0]), arm_joint_ids=indices[:14],
                       head_joint_ids=indices[14:], joint_signs=signs, velocity_limits=[4.] * 16)
        np.testing.assert_array_equal(adapter.joint_limits[:2], [[-1.5, 1.], [-1., 1.5]])
        np.testing.assert_array_equal(adapter.limits[1], [-17., 17.])
        np.testing.assert_array_equal(adapter.velocity_limits, [4.] * 16)
        initial = d.joint_pos.clone()
        states = adapter.read_states(sim_time_s=0.)
        for env, state in zip((2, 0), states):
            np.testing.assert_array_equal(state.positions, initial[env, indices].numpy() * signs)
        tau = np.stack((np.arange(16.), -np.arange(16.)))
        adapter.write_efforts(tau, sim_time_s=0.)
        adapter.verify_efforts()
        self.assertEqual((robot.steps, robot.writes), (0, 1))
        np.testing.assert_array_equal(d.joint_effort_target[[2, 0]][:, indices], tau * signs)
        np.testing.assert_array_equal(d.joint_effort_target[1], 3.)
        np.testing.assert_array_equal(d.joint_effort_target[:, [7, 15]], 3.)
        robot.flush_and_step()
        with self.assertRaisesRegex(RuntimeError, "stale"):
            adapter.verify_efforts()
        after = adapter.read_states(sim_time_s=0.001)
        np.testing.assert_array_equal(states[0].positions, initial[2, indices].numpy() * signs)
        np.testing.assert_array_equal(after[1].efforts, tau[1])
        np.testing.assert_array_equal(after[0].accelerations, tau[0])
        np.testing.assert_allclose(after[1].velocities, tau[1] * 0.001)

    def test_stale_duplicate_or_invalid_efforts_never_partially_written(self):
        robot = Articulation()
        adapter = bind(robot)
        tau = np.zeros((2, 16))
        with self.assertRaises(RuntimeError):
            adapter.write_efforts(tau, sim_time_s=0.)
        adapter.read_states(sim_time_s=0.)
        with self.assertRaises(RuntimeError):
            adapter.write_efforts(tau, sim_time_s=0.001)
        for invalid in (np.nan, 19., -19.):
            tau[1, 5] = invalid
            with self.assertRaises(ValueError):
                adapter.write_efforts(tau, sim_time_s=0.)
        self.assertEqual(robot.writes, 0)
        adapter.write_efforts(torch.zeros((2, 16)), sim_time_s=0.)
        row = adapter.for_env(2)
        row.read_state()
        with self.assertRaisesRegex(RuntimeError, "duplicate"):
            row.write_effort(np.ones(16))
        self.assertEqual(robot.writes, 1)
        robot.data.joint_effort_target[0, 9] = 5.
        with self.assertRaisesRegex(RuntimeError, "overwritten"):
            adapter.verify_efforts()

    def test_reset_fixed_head_only_changes_selected_row(self):
        robot = Articulation(head=False)
        d = robot.data
        d.joint_vel[:] = 0.1
        initial = d.joint_pos.clone()
        batch = bind(robot, fixed_head=(0.2, -0.1), joint_signs=[-1] * 14)
        with self.assertRaises(ValueError):
            batch.read_state()
        with self.assertRaises(ValueError):
            batch.for_env(1)
        adapter = batch.for_env(2)
        with self.assertRaises(ValueError):
            adapter.set_initial_state(ResetSpec([0.] * 14, head_q=(0., 0.)))
        self.assertEqual(robot.resets, 0)
        d.applied_torque[2, 0] = torch.nan
        adapter.set_initial_state(ResetSpec([0.25] * 14))
        self.assertEqual(robot.resets, 1)
        state = adapter.read_state()
        np.testing.assert_array_equal(state.positions, [0.25] * 14 + [0.2, -0.1])
        np.testing.assert_array_equal(state.velocities, 0.)
        np.testing.assert_array_equal(state.efforts, 0.)
        np.testing.assert_array_equal(d.joint_pos[:2], initial[:2])
        np.testing.assert_array_equal(d.joint_effort_target[:2], 3.)
        np.testing.assert_array_equal(d.joint_pos[2, [7, 15]], initial[2, [7, 15]])
        np.testing.assert_array_equal(d.joint_effort_target[2, [7, 15]], 3.)
        np.testing.assert_array_equal(d.joint_pos[2, :7], -0.25)

    def test_invalid_mapping_gains_and_feedback(self):
        robot = Articulation()
        for kwargs in (dict(dt=0.004), dict(env_ids=[]), dict(env_ids=[-1]), dict(env_ids=[3]),
                       dict(env_ids=[0, 0]), dict(env_ids=[False]), dict(joint_signs=[1] * 15 + [0]),
                       dict(arm_joint_ids=range(14)), dict(head_joint_ids=[16, 17])):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                bind(robot, **kwargs)
        robot.actuators["motor"].is_implicit_model = False
        with self.assertRaisesRegex(ValueError, "implicit actuator"):
            bind(robot)
        robot.actuators["motor"].is_implicit_model = True
        robot.data.joint_damping[0, 1] = 2.
        with self.assertRaisesRegex(ValueError, "PD"):
            bind(robot)
        row = bind(robot, [2])
        robot.data.joint_pos[2, 0] = torch.nan
        with self.assertRaisesRegex(RuntimeError, "feedback"):
            row.read_state()
        self.assertEqual(robot.writes, 0)

    def test_embedded_leases_share_one_clock_and_keep_finger_commands(self):
        robot = Articulation()
        batch = bind(robot)
        with (guests(2) as (pool, _), pool.attach(batch.for_env(2)) as a,
              pool.attach(batch.for_env(0)) as b):
            a.begin_episode(initial=ResetSpec([0.1] * 14))
            b.begin_episode()
            for step in range(5):
                for session in (a, b):
                    session.before_step(sim_time_s=12 + step * 0.001)
                robot.data.joint_effort_target[:, [7, 15]] = 4.
                batch.verify_efforts()
                robot.flush_and_step()
                for session in (a, b):
                    frame = session.after_step(sim_time_s=12 + (step + 1) * 0.001)
                    self.assertEqual(frame.step_id, step + 1)
                    self.assertAlmostEqual(frame.sim_time_s, (step + 1) * 0.001)
            self.assertEqual((robot.steps, robot.writes), (5, 11))
            np.testing.assert_array_equal(robot.data.applied_torque[:, [7, 15]], 4.)

    def test_importable_host_loop_uses_distinct_cadences_and_releases_lease(self):
        robot = Articulation()
        host = LabHost(robot)
        adapter = bind(robot, [2], clock=lambda: host.current_time_step_index * 0.001)
        events = []
        with guests() as (pool, bridges):
            with self.assertRaisesRegex(ValueError, "independently"):
                run_episode(pool, host, host, adapter, steps=1, gripper_joint_ids=[0],
                            gripper_positions=lambda frame: [0.])
            self.assertFalse(bridges)
            result = run_episode(
                pool, host, host, adapter, steps=80, timing=HostTiming(render_hz=50),
                action=lambda runtime, frame: events.append(frame.step_id),
                observe=lambda frame: frame.sim_time_s, gripper_joint_ids=[7, 15],
                gripper_positions=lambda frame: [0.01, 0.02],
            )
            self.assertEqual(bridges[0].closed, 1)
            self.assertEqual(events, [0, 40])
            self.assertEqual([obs["step_id"] for obs in result["observations"]], [40, 80])
            self.assertAlmostEqual(result["sim_s"], 0.08)
            self.assertEqual(host.rendered, [20, 40, 60, 80])
            self.assertEqual((robot.steps, robot.writes), (80, 80))
            np.testing.assert_allclose(robot.data.joint_pos_target[2, [7, 15]], [0.01, 0.02])
            np.testing.assert_array_equal(robot.data.joint_pos_target[:2], 0.)

    def test_overwrite_fault_stops_before_host_step_and_releases_lease(self):
        robot = Articulation()
        host = LabHost(robot)

        def clobber_arm(frame):
            robot.data.joint_effort_target[0, 0] = 15.
            return [0.]

        with guests() as (pool, bridges):
            with self.assertRaisesRegex(RuntimeError, "overwritten"):
                run_episode(pool, host, host, bind(robot, [0]), steps=1, gripper_joint_ids=[7],
                            gripper_positions=clobber_arm)
            self.assertEqual(bridges[0].closed, 1)
            self.assertEqual(robot.steps, 0)
