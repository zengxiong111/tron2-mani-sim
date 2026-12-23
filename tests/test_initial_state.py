import importlib.util
import unittest

from tron2_sim.initial_state import MuJoCoInitialState


@unittest.skipUnless(importlib.util.find_spec("mujoco"), "requires MuJoCo")
class InitialStateTests(unittest.TestCase):
    def test_restore_physical_scene_and_verify_readback(self):
        from tron2_sim.contact_scene import ContactScene

        scene = ContactScene()
        m, d = scene.model, scene.data
        initial = MuJoCoInitialState.capture(m, d)
        scene.lift()
        with self.assertRaisesRegex(RuntimeError, "qpos"):
            initial.verify(m, d)
        d.qvel[0] = 1.
        with self.assertRaisesRegex(ValueError, "stationary"):
            MuJoCoInitialState.capture(m, d)
        for _ in range(2):
            errors = initial.restore(m, d)
            scene.gripper.reset()
            self.assertEqual(max(errors.values()), 0.)
            self.assertEqual(initial.initial_state_id, MuJoCoInitialState.capture(m, d).initial_state_id)
            self.assertFalse(scene.gripper.is_holding())
            scene.lift()
            self.assertTrue(scene.gripper.is_holding())

    def test_randomized_properties_metadata_and_cache_are_rebuilt(self):
        import json
        from tron2_sim.contact_scene import ContactScene

        scene = ContactScene()
        m, d = scene.model, scene.data
        meta = dict(target="target", seed=7)
        initial = MuJoCoInitialState.capture(m, d, metadata=meta)
        saved = json.loads(json.dumps(initial.to_dict()))
        restored = MuJoCoInitialState.from_dict(saved)
        self.assertEqual(restored.initial_state_id, initial.initial_state_id)
        meta["seed"] += 1
        self.assertNotEqual(MuJoCoInitialState.capture(m, d, metadata=meta).initial_state_id,
                            initial.initial_state_id)
        m.geom("target").friction[0] += .2
        m.body("target").mass[:] *= 2.
        m.light_diffuse[:] = 0.
        with self.assertRaisesRegex(RuntimeError, "body_mass"):
            restored.verify(m, d)
        cache = ["expired"]
        restored.restore(m, d, clear=(cache.clear, scene.gripper.reset))
        self.assertFalse(cache)
        self.assertEqual(max(initial.verify(m, d).values()), 0.)
        saved["fields"][1][2][0] = .5
        with self.assertRaisesRegex(ValueError, "stationary"):
            MuJoCoInitialState.from_dict(saved)

    def test_standby_generation_and_new_readback(self):
        from tron2_sim import MuJoCoAdapter, StandbyReset
        if __package__:
            from .test_adapters import MuJoCoTests
            from .test_embedded import guests
        else:
            from test_adapters import MuJoCoTests
            from test_embedded import guests

        m, d = MuJoCoTests.scene()
        adapter = MuJoCoAdapter(m, d)
        initial = MuJoCoInitialState.capture(m, d)
        with guests(2) as (pool, bridges), StandbyReset(pool, adapter, initial) as pair:
            lease, record = pair.start()
            self.assertFalse(record["prepared"])
            for _ in range(3):
                old = lease.runtime
                frame = old.snapshot()
                h = old.submit_move_j([.1]*14, duration=1)
                d.qpos[adapter.qi[0]] = .6
                lease, record = pair.reset()
                self.assertTrue(record["prepared"])
                self.assertEqual(h.result().status, "reset")
                with self.assertRaisesRegex(RuntimeError, "closed"):
                    old.hold()
                self.assertEqual(lease.runtime.snapshot().step_id, 0)
                self.assertEqual(lease.runtime.snapshot().q[0], 0.)
                with self.assertRaisesRegex(RuntimeError, "STALE_OBSERVATION"):
                    lease.runtime.submit_move_j([0.]*14, duration=1, observed=frame)
        self.assertTrue(all(b.closed == 1 for b in bridges))
