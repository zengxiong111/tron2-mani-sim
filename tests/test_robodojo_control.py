"""Offline EvalEnv contract checks, without Kit, RoboDojo assets or QEMU."""

from importlib.util import find_spec
from types import SimpleNamespace
import unittest

import numpy as np

from examples.robodojo_control import run_general_pickup
from tron2_sim import HostTiming, ResetSpec

if __package__:
    from .test_embedded import guests
    from .test_isaac_lab import Articulation, bind
else:
    from test_embedded import guests
    from test_isaac_lab import Articulation, bind


class SingleRobot(Articulation):
    num_instances = 1


class EvalFixture:
    """Mirror the coupled-arm layout and step ownership of 09bd5f5e."""

    num_envs = 1
    task_name = "general_pickup"
    step_lim = 200
    physx_monitor_enabled = False
    height = 0.
    extra_steps = 0

    def __init__(self):
        self.success, self.end_flag, self.take_action_cnt = [True], [False], [0]
        self.unstable_envs = set()
        robot = self.robot = SingleRobot()
        self.clock = SimpleNamespace(current_time_step_index=600, get_physics_dt=lambda: .001)
        scene = SimpleNamespace(articulations={"robot0": robot})
        self.host = SimpleNamespace(cfg=SimpleNamespace(decimation=1), physics_dt=.001, scene=scene,
                                    sim=self.clock, _sim_step_counter=500)
        self.sim = SimpleNamespace(unwrapped=self.host)
        arms = [SimpleNamespace(type="target", arm_joint_indices=list(range(i, i+7)),
                                gripper_joint_indices=[i+7]) for i in (0, 8)]
        self.robot_manager = SimpleNamespace(scene=scene, robot_list=arms, robot_key=[robot, robot])
        self.adapter = bind(robot, env_ids=(0,), clock=lambda: self.clock.current_time_step_index * .001)
        self.layout = SimpleNamespace(layout_valid=[True], get_instance_name=lambda **_: "apple",
                                      get_instance_pose=lambda **_: ([0., 0., self.height], None))
        self.scene_manager = SimpleNamespace(layout_manager=self.layout)
        parser = SimpleNamespace(pre_state=[{"apple": {"pose": [0., 0., 0.]}}])
        self.reward_manager = SimpleNamespace(env=self, check_list=[[]], func_parser=parser, step=self.score)
        self.registrations = 0
        self.evaluations = []
        self.renders = []

    def run_reward(self):
        self.registrations += 1
        self.reward_manager.check_list[0].append([("is_lift", dict(label="target", z_threshold=.1))])

    def score(self, env_idx_list):
        self.evaluations.append(self.robot.steps)
        if self.height > .1:
            self.reward_manager.check_list[0].pop(0)

    def is_episode_end(self):
        if not self.reward_manager.check_list[0]:
            self.end_flag[0] = True
        elif self.take_action_cnt[0] >= self.step_lim:
            self.end_flag[0], self.success[0] = True, False
        return self.end_flag[0]

    def get_control_empty(self, env_idx_list):
        return [0]

    def sim_step(self, *, render):
        self.robot.flush_and_step()
        self.clock.current_time_step_index += 1 + self.extra_steps
        self.host._sim_step_counter += 1
        if render:
            self.renders.append(self.robot.steps)


@unittest.skipUnless(find_spec("torch"), "requires PyTorch")
class DojoTests(unittest.TestCase):
    def play(self, env, action=lambda *_: None, **kwargs):
        with guests() as (pool, _):
            return run_general_pickup(env, pool, env.adapter, action, steps=85, timing=HostTiming(),
                                      initial=ResetSpec(arm_q=np.zeros(14)), **kwargs)

    def test_native_loop_only_scores_after_actions_and_stops_at_first_success(self):
        env = EvalFixture()
        env.run_reward()  # Fast-RUA.open already did this.
        calls = []

        def action(runtime, frame):
            calls.append(frame.step_id)
            env.height = .1 if frame.step_id == 0 else .101

        result = self.play(env, action)
        self.assertTrue(result["success"] and result["done"])
        self.assertEqual(result["reward"], 1.)
        self.assertEqual(env.registrations, 1)
        self.assertEqual(calls, [0, 40])
        self.assertEqual(env.evaluations, [40, 80])
        self.assertEqual(env.renders, [40, 80])
        self.assertEqual(result["physics_steps"], 80)
        self.assertEqual(result["final"]["step_id"], 80)

    def test_initial_success_flag_never_grants_reward(self):
        env = EvalFixture()
        result = self.play(env)
        self.assertTrue(result["truncated"])
        self.assertEqual(result["reward"], 0.)
        self.assertFalse(result["done"] or result["success"])
        self.assertEqual(env.registrations, 1)
        self.assertEqual(env.evaluations, [40, 80, 85])
        env = EvalFixture()
        env.step_lim = 1
        result = self.play(env)
        self.assertEqual(result["physics_steps"], 40)
        self.assertTrue(result["done"])
        self.assertFalse(result["success"] or result["truncated"])

    def test_wrong_task_robot_binding_or_step_config_rejected_before_physics(self):
        for alter in (lambda e: setattr(e, "task_name", "stack_blocks"),
                      lambda e: e.robot_manager.robot_key.pop(),
                      lambda e: e.robot_manager.robot_key.__setitem__(1, SingleRobot()),
                      lambda e: e.robot_manager.robot_list[0].arm_joint_indices.pop(),
                      lambda e: setattr(e.host.cfg, "decimation", 3),
                      lambda e: setattr(e.host, "physics_dt", 1/60),
                      lambda e: e.reward_manager.check_list[0].append([("is_lift", {"label": "other"})]),
                      lambda e: setattr(e, "height", .11),
                      lambda e: e.unstable_envs.add(0)):
            env = EvalFixture()
            alter(env)
            with self.subTest(alter=alter), self.assertRaises(ValueError):
                self.play(env)
            self.assertEqual(env.robot.steps, 0)

    def test_extra_steps_and_effort_override_are_detected(self):
        env = EvalFixture()
        env.extra_steps = 1
        with self.assertRaisesRegex(RuntimeError, "one RoboDojo physics step"):
            self.play(env)
        env = EvalFixture()
        with self.assertRaisesRegex(RuntimeError, "one RoboDojo physics step"):
            self.play(env, lambda *_: setattr(env.host.cfg, "decimation", 2))
        self.assertEqual(env.robot.steps, 0)
        for field, message in (("joint_effort_target", "overwritten"), ("joint_stiffness", "PD gains")):
            env = EvalFixture()

            def overwrite(frame):
                getattr(env.robot.data, field)[0, 0] = 42.

            with self.subTest(field=field), self.assertRaisesRegex(RuntimeError, message):
                self.play(env, gripper=overwrite)
            self.assertEqual(env.robot.steps, 0)
