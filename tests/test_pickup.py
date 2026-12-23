"""End-to-end test against the prepared firmware, with a real free object."""

import os
import unittest

from tron2_sim import HostTiming, MuJoCoInitialState, VMPool


@unittest.skipUnless(os.environ.get("TRON2_LIVE") == "1", "requires prepared DACH guest and MuJoCo")
class PickupTests(unittest.TestCase):
    def test_guard_contact_retreat_lift_and_release(self):
        from examples.tron2_pickup import build_scene, run

        adapter = build_scene(obstruction=True)
        initial = MuJoCoInitialState.capture(adapter.model, adapter.data)
        log = {}
        with VMPool() as pool, pool.attach(adapter) as session:
            run(adapter, session, HostTiming("realtime"), .5, log, initial=initial, obstruct=True)
        self.assertGreater(log["obstruction"]["force_n"], 0)
        stop, retreat, retry = log["actions"]
        self.assertEqual(stop["status"], "blocked")
        self.assertTrue(stop["diagnostics"]["stop_confirmed"])
        self.assertEqual(retreat["diagnostics"]["retreat_from"], stop["action_id"])
        self.assertTrue(retreat["reached"] and retry["reached"])
        self.assertTrue(log["lift"]["gripper"]["holding"])
        self.assertEqual(log["reward"], 1)
        self.assertGreater(log["rise_m"], .10)
        self.assertLess(abs(log["distractor_rise_m"]), .001)
        self.assertFalse(log["release"]["gripper"]["holding"])
