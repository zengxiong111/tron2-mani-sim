"""Host ownership checks. Isaac uses a recording NumPy articulation, never Kit."""

from importlib.util import find_spec
from types import SimpleNamespace
import unittest

import numpy as np

from tron2_sim.adapters import IsaacAdapter, MuJoCoAdapter
from tron2_sim.backends import motor_subset
from tron2_sim.protocol import NAMES
from tron2_sim.reset import ResetSpec


# Interleave two grippers at the XPolicyLab action boundaries, add an unrelated
# joint and swap head order. No host DOF is safe to identify by position alone.
DOFS = (*NAMES[:7], "left_grip", *NAMES[7:14], "right_grip", *NAMES[14:][::-1], "object")
EXTRA = [7, 15, 18]
LIMITS = np.tile([-20., 20.], (16, 1))
RANGES = np.tile([-2., 2.], (16, 1))
SPEC = ResetSpec(np.linspace(-1., 1., 14), head_q=(0.12, -0.34))


class View:
    count = 2
    dof_names = DOFS

    def is_physics_handle_valid(self):
        return True

    def __init__(self):
        self.steps = 0
        self.q = np.arange(38.).reshape(2, 19) * 0.01
        self.dq = self.q.copy()
        self.tau = self.q.copy()
        self.stiffness = np.zeros_like(self.q)
        self.stiffness[:, EXTRA] = 100.  # host grippers may have drives

    def get_dof_types(self, dof_names):
        return ["Rotation"] * len(dof_names)

    def get_gains(self, *, indices, joint_indices):
        k = self.stiffness[np.ix_(indices, joint_indices)]
        return k, np.zeros_like(k)

    def get_joint_positions(self, *, indices, joint_indices):
        return self.q[np.ix_(indices, joint_indices)]

    def get_joint_velocities(self, *, indices, joint_indices):
        return self.dq[np.ix_(indices, joint_indices)]

    def get_applied_joint_efforts(self, *, indices, joint_indices):
        return self.tau[np.ix_(indices, joint_indices)]

    def set_joint_positions(self, q, *, indices, joint_indices):
        self.q[np.ix_(indices, joint_indices)] = q

    def set_joint_velocities(self, dq, *, indices, joint_indices):
        self.dq[np.ix_(indices, joint_indices)] = dq

    def set_joint_efforts(self, tau, *, indices, joint_indices):
        self.tau[indices] = 0.  # Kit 5.1 fills unselected efforts with zeros.
        self.tau[np.ix_(indices, joint_indices)] = tau

    def step(self):
        self.steps += 1
        self.dq += self.tau * 0.001


def bind(robot, index=None, **kwargs):
    return IsaacAdapter(robot, env_index=index, dt=0.001, limits=LIMITS, joint_limits=RANGES, **kwargs)


class AdapterTests(unittest.TestCase):
    def test_names_and_conflicts(self):
        self.assertEqual([DOFS[i] for i in motor_subset(DOFS)], list(NAMES))
        self.assertEqual(motor_subset(("arm",) + DOFS[1:], name_map={NAMES[0]: "arm"}), motor_subset(DOFS))
        for joints, aliases in ((DOFS[1:], None), (DOFS + (NAMES[0],), None),
                                (DOFS, {NAMES[0]: NAMES[1]}), (DOFS, {"foo": "object"})):
            with self.assertRaises(ValueError):
                motor_subset(joints, name_map=aliases)
        with self.assertRaises(ValueError):
            motor_subset(DOFS, fixed_head=True)
        with self.assertRaises(ValueError):
            motor_subset(NAMES[:-1], fixed_head=True)

    def test_shared_host_one_step_for_two_instances(self):
        world = View()
        untouched_q, untouched_tau = world.q.copy(), world.tau.copy()
        a, b = bind(world, 0), bind(world, 1)
        np.testing.assert_allclose(b.read_state().positions, world.q[1, b.indices])
        b.set_initial_state(SPEC)
        np.testing.assert_array_equal(world.q[0], untouched_q[0])
        np.testing.assert_array_equal(b.read_state().positions, SPEC.arm_q + SPEC.head_q)
        np.testing.assert_array_equal(world.q[:, EXTRA], untouched_q[:, EXTRA])
        for step in range(1000):
            a.read_state()
            b.read_state()
            a.write_effort(np.arange(16.))
            if step < 500:
                b.write_effort(-np.arange(16.))
            world.step()
            for _ in range(2):
                np.testing.assert_allclose(a.read_state().accelerations, np.arange(16.), atol=1e-10)
        self.assertEqual(world.steps, 1000)
        np.testing.assert_array_equal(world.tau[:, EXTRA], untouched_tau[:, EXTRA])
        np.testing.assert_array_equal(world.tau[0, a.indices], np.arange(16.))
        np.testing.assert_array_equal(world.tau[1, b.indices], -np.arange(16.))

    def test_single_articulation_preflight(self):
        props = np.zeros(len(DOFS), dtype=[("type", int), ("stiffness", float),
                                           ("damping", float), ("maxVelocity", float)])
        props["type"] = 1
        props["maxVelocity"] = 2.
        props["stiffness"][EXTRA] = 10.
        robot = SimpleNamespace(dof_properties=props, handles_initialized=True, dof_names=DOFS)
        np.testing.assert_allclose(bind(robot).velocity_limits, 2.)
        props["damping"][0] = 0.01
        with self.assertRaisesRegex(ValueError, "PD"):
            bind(robot)
        props["type"][0] = 2
        with self.assertRaisesRegex(ValueError, "rotational"):
            bind(robot)

    def test_bad_inputs_do_not_write(self):
        world = View()
        original = world.tau.copy()
        world.stiffness[0, 14] = 0.01
        with self.assertRaisesRegex(ValueError, "PD"):
            bind(world, 0)
        for index in (None, -1, 2):
            with self.assertRaises(ValueError):
                bind(world, index)
        with self.assertRaises(ValueError):
            bind(world, 1, meters_per_unit=0.01)
        for bad in (LIMITS[:-1], -LIMITS, np.full((16, 2), np.nan)):
            with self.assertRaises(ValueError):
                IsaacAdapter(world, env_index=1, dt=0.001, limits=bad, joint_limits=RANGES)
        a = bind(world, 1)
        for tau in (np.zeros(14), np.full(16, np.nan), np.full(16, 21.)):
            with self.assertRaises(ValueError):
                a.write_effort(tau)
        np.testing.assert_array_equal(world.tau, original)


@unittest.skipUnless(find_spec("mujoco"), "requires optional MuJoCo Python package")
class MuJoCoTests(unittest.TestCase):
    @staticmethod
    def scene(*, dofs=DOFS, first='motor', extra='', gear='1', timestep='0.001'):
        import mujoco as mj

        bodies, motors = [], []
        for i, name in enumerate(dofs):
            bodies.append(f'<body><joint name="{name}" range="-2 2"/><geom type="sphere" size=".01"/></body>')
            kind = first if i == 0 else "motor"
            motors.append(f'<{kind} joint="{name}" gear="{gear}" ctrlrange="-20 20"/>')
        # A free body forces qpos and qvel addresses to differ. Actuator
        # indices have yet another order, including unrelated actuators.
        xml = f"""<mujoco><compiler angle="radian"/><option timestep="{timestep}"/>
            <worldbody><body><freejoint/><geom type="sphere" size=".015"/></body>
            {''.join(bodies)}</worldbody><actuator>{''.join(motors[::-1])}{extra}</actuator></mujoco>"""
        model = mj.MjModel.from_xml_string(xml)
        return model, mj.MjData(model)

    def test_indexed_state_reset_and_write(self):
        model, d = self.scene()
        d.time = 3.5
        d.qpos[7:] = np.arange(19.) * 0.01
        d.qvel[6:] = np.arange(19.) * -0.01
        d.ctrl[:] = 7.
        q, v = d.qpos.copy(), d.qvel.copy()
        adapter = MuJoCoAdapter(model, d)
        expected = np.array([DOFS.index(n) for n in NAMES])
        np.testing.assert_allclose(adapter.read_state().positions, expected * 0.01)
        np.testing.assert_allclose(adapter.read_state().velocities, expected * -0.01)
        with self.assertRaises(ValueError):
            adapter.set_initial_state(ResetSpec([3.] * 14))
        np.testing.assert_array_equal(d.qpos, q)
        adapter.set_initial_state(SPEC)
        adapter.write_effort(np.arange(16.))
        np.testing.assert_array_equal(adapter.read_state().positions, SPEC.arm_q + SPEC.head_q)
        np.testing.assert_array_equal(d.ctrl[18 - expected], np.arange(16.))
        np.testing.assert_array_equal(d.ctrl[18 - np.asarray(EXTRA)], 7.)
        np.testing.assert_array_equal(d.qpos[7 + np.asarray(EXTRA)], q[7 + np.asarray(EXTRA)])
        np.testing.assert_array_equal(d.qvel[6 + np.asarray(EXTRA)], v[6 + np.asarray(EXTRA)])
        self.assertEqual(d.time, 3.5)

    def test_direct_unit_gain_and_unique_actuator_required(self):
        for args in (dict(first="position"), dict(gear="2"), dict(timestep=".01"),
                     dict(extra=f'<motor joint="{NAMES[0]}"/>')):
            m, d = self.scene(**args)
            with self.assertRaises(ValueError):
                MuJoCoAdapter(m, d)
            np.testing.assert_array_equal(d.ctrl, 0.)

    def test_head_requires_explicit_configuration(self):
        m, d = self.scene(dofs=DOFS[:16])
        for fixed in (None, [np.nan, 0.], [0., 3.]):
            with self.assertRaises(ValueError):
                MuJoCoAdapter(m, d, fixed_head=fixed)
        a = MuJoCoAdapter(m, d, fixed_head=(0.1, -0.2))
        a.set_initial_state(ResetSpec(SPEC.arm_q))
        np.testing.assert_allclose(a.read_state().positions[14:], [0.1, -0.2])
        with self.assertRaises(ValueError):
            a.set_initial_state(SPEC)
        a.write_effort(np.arange(16.))
        np.testing.assert_array_equal(d.ctrl[[0, 8]], 0.)
        np.testing.assert_array_equal(d.ctrl[[1, 9]], [13., 6.])
        np.testing.assert_array_equal(a.limits[-2:], 0.)
