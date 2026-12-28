"""Offline visual scoring, independent of Kit, the policy and the controller."""

import json
import unittest
from importlib.util import find_spec
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from validation.isaac_visual_audit import (
    CAMERAS,
    audit,
    cylinders,
    evaluate,
    intersections,
    pose_at,
    selections,
    summarize,
)


def camera():
    # Looking down at a 34 mm tall part from half a metre above its centre.
    t = np.diag([1.0, -1.0, -1.0, 1.0])
    t[2, 3] = 0.5
    k = np.array([[200.0, 0.0, 100.0], [0.0, 200.0, 90.0], [0.0, 0.0, 1.0]])
    return {"depth": np.full((181, 201), 0.483), "k": k, "t": t}


class GeometryTests(unittest.TestCase):
    def setUp(self):
        self.scene = dict(
            **camera(),
            center=np.zeros(3),
            rotation=np.eye(3),
            tiers=[(0.034, -0.017, 0.017)],
        )

    def test_caps_wall_parallel_rays_and_nearest_tier(self):
        tiers = [(0.015, -0.02, 0.0), (0.03, 0.0, 0.02)]
        rays = np.array([[0.0, 0.0, 1.0], [0.04, 0.0, 1.0], [0.2, 0.0, 1.0]])
        depth = intersections(np.array([0.0, 0.0, -0.5]), rays, tiers)
        np.testing.assert_allclose(depth, [0.48, 0.5, np.inf])
        side = intersections(
            np.array([-0.5, 0.0, 0.01]), np.array([[1.0, 0.0, 0.0]]), tiers
        )
        self.assertAlmostEqual(side[0], 0.47)

    def test_depth_partition_and_invisible_click(self):
        d = self.scene["depth"]
        d[90, 100] = 0.0
        d[90, 101] = np.nan
        d[90, 99] = 0.450
        d[91, 99] = 0.550
        p = {"kind": "model_pixel", "norm1000": [500, 500]}
        result = evaluate(**self.scene, points=[p])
        self.assertEqual(
            [result[k] for k in ("invalid_px", "closer_px", "farther_px")], [2, 1, 1]
        )
        self.assertEqual(result["visible_px"], result["full_px"] - 4)
        click = result["selections"][0]
        self.assertFalse(click["hit_visible"])
        self.assertEqual(click["to_nearest_visible_px"], 1.0)
        self.assertNotIn("depth_point_to_solid_mm", click)
        d.fill(0.2)
        blocked = evaluate(**self.scene, points=[p])
        self.assertEqual(blocked["visible_px"], 0)
        self.assertIsNone(blocked["selections"][0]["to_nearest_visible_px"])
        self.assertAlmostEqual(
            blocked["selections"][0]["depth_point_to_solid_mm"], 283.0
        )

    def test_clipping_is_separate_from_occlusion(self):
        self.scene["k"][0, 2] = 200.0
        partial = evaluate(**self.scene)
        self.assertGreater(partial["outside_frame_px"], 0)
        self.assertGreater(partial["visible_px"], 0)
        self.assertEqual(partial["closer_px"], 0)
        self.scene["k"][0, 2] = 235.0
        outside = evaluate(**self.scene)
        self.assertEqual(outside["inframe_px"], 0)
        self.assertEqual(outside["clipped_fraction"], 1.0)
        self.assertIsNone(outside["visible_fraction_inframe"])

    def test_only_action_is_a_model_click(self):
        event = {
            "action": {"camera": "head", "x1000": 550, "y1000": 500},
            "visual": {
                "camera": "head",
                "pixel": [100, 90],
                "world": [0.003, 0.004, 0.017],
                "confidence": 0.92,
            },
            "click": {"pixel": [110, 90]},
            "disks": [["head", {"pixel": [30, 20]}]],
        }
        points = selections(event)
        record = {
            name: evaluate(**self.scene, points=pts) for name, pts in points.items()
        }
        raw, visual, legacy = record["head"]["selections"]
        self.assertTrue(raw["hit_visible"])
        self.assertAlmostEqual(raw["to_top_center_px"], 10.0)
        self.assertAlmostEqual(raw["depth_point_to_top_center_mm"], 24.15)
        self.assertNotIn("estimated_top_to_true_top_mm", raw)
        self.assertAlmostEqual(visual["depth_point_to_top_center_mm"], 0)
        self.assertAlmostEqual(visual["estimated_top_to_true_top_mm"], 5)
        self.assertEqual(visual["confidence"], 0.92)
        self.assertFalse(legacy["hit_visible"])
        groups = summarize([record])["head"]["selection_stats"]
        self.assertEqual(set(groups), {"model_pixel", "visual", "geometric_candidate"})
        self.assertEqual(groups["model_pixel"]["total"], 1)
        self.assertEqual(groups["visual"]["hits"], 1)
        self.assertEqual(selections({"action": "CLOSE", "visual": None})["head"], [])

    def test_invalid_camera_or_tolerance(self):
        for key in ("k", "t", "tolerance_mm"):
            with self.subTest(key=key), self.assertRaises(ValueError):
                evaluate(
                    **{
                        **self.scene,
                        key: np.zeros((3, 3)) if key != "tolerance_mm" else np.nan,
                    }
                )

    @unittest.skipUnless(find_spec("scipy"), "requires SciPy")
    def test_shortest_rotation_and_no_unbracketed_or_missing_trace(self):
        track = {
            0: [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
            40: [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        }
        xyz, rot, info = pose_at(track, [0, 40], 20)
        np.testing.assert_allclose(xyz, [0.5, 0, 0])
        np.testing.assert_allclose(rot[:2, 0], [0, 1], atol=1e-8)
        self.assertEqual(info["steps"], 40)
        self.assertEqual(pose_at(track, [0, 40], 40)[2]["steps"], 0)
        for step in (-1, 41):
            with self.assertRaisesRegex(ValueError, "unbracketed"):
                pose_at(track, [0, 40], step)
        with self.assertRaisesRegex(ValueError, "missing physics"):
            pose_at(track, [0, 80], 20)


@unittest.skipUnless(
    find_spec("pxr") and find_spec("scipy"), "requires usd-core and SciPy"
)
class RunTests(unittest.TestCase):
    def test_archived_run_uses_scene_units_and_exact_sensor_step(self):
        from pxr import Usd, UsdGeom

        with TemporaryDirectory() as folder:
            run = Path(folder)
            cabinet = run / "cabinet.usda"
            stage = Usd.Stage.CreateNew(str(cabinet))
            UsdGeom.SetStageMetersPerUnit(stage, 0.01)
            tier = UsdGeom.Cylinder.Define(stage, "/World/Puck/Tier0")
            tier.CreateRadiusAttr(3.4)
            tier.CreateHeightAttr(3.4)
            tier.CreateAxisAttr("Z")
            stage.GetRootLayer().Save()
            np.testing.assert_allclose(cylinders(stage), [[0.034, -0.017, 0.017]])
            trace = run / "trace.jsonl"
            trace.write_text(
                "".join(
                    json.dumps({"step_id": i, "puck": [0, 0, 0, 1, 0, 0, 0]}) + "\n"
                    for i in (40, 80)
                )
            )
            event = {
                "step_id": 50,
                "action": {"camera": "head", "x1000": 500, "y1000": 500},
                "visual": {
                    "camera": "left_wrist",
                    "pixel": [100, 90],
                    "world": [0, 0, 0.017],
                    "confidence": 0.9,
                },
            }
            (run / "events.json").write_text(json.dumps([event]))
            frames = run / "frames"
            frames.mkdir()
            cam = camera()
            for i, step in enumerate([50, 80]):
                (frames / f"{i:03d}.json").write_text(json.dumps({"step_id": step}))
                for name in CAMERAS:
                    np.savez(
                        frames / f"{i:03d}-{name}.npz",
                        step_id=step,
                        K=cam["k"],
                        T=cam["t"],
                        depth=cam["depth"],
                    )
            extra = [
                {"frame": 0, "camera": "head", "xy": [0, 0], "kind": "model_pixel"}
            ]
            out = audit(run, cabinet, trace, extra=extra)
            self.assertEqual(out["frame_count"], 2)
            self.assertEqual(out["event_count"], 1)
            head = out["summary"]["head"]["selection_stats"]
            self.assertEqual(head["model_pixel"]["total"], 1)
            self.assertEqual(head["external_selection"]["hits"], 0)
            wrist = out["summary"]["left_wrist"]["selection_stats"]
            self.assertEqual(set(wrist), {"visual"})
            self.assertEqual(wrist["visual"]["hits"], 1)
            self.assertNotIn(folder, json.dumps(out, allow_nan=False))
            np.savez(frames / "000-head.npz", step_id=51)
            with self.assertRaisesRegex(ValueError, "unsynchronized"):
                audit(run, cabinet, trace)


if __name__ == "__main__":
    unittest.main()
