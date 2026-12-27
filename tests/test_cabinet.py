"""Check the same stepped part and ring geometry used by both engines."""

import math
import unittest

from tron2_sim.cabinet import Cabinet


class CabinetTests(unittest.TestCase):
    def test_recess_support_and_lip(self):
        c = Cabinet()
        tiers = c.part()
        self.assertAlmostEqual(sum(h for _, _, h in tiers), c.height)
        self.assertAlmostEqual(c.center[2] + tiers[0][0] - tiers[0][2] / 2, c.shelf)
        self.assertAlmostEqual(
            c.center[2] + tiers[-1][0] + tiers[-1][2] / 2, c.shelf + c.height
        )
        items = c.geometry()
        self.assertEqual(len(items), len({g[0] for g in items}))
        ring = [g for g in items if g[0].startswith("ring1_")]
        self.assertEqual(len(ring), 32)
        for _, _, pos, dims, _, _, solid in ring:
            self.assertTrue(solid)
            aperture = math.dist(pos[:2], c.center[:2]) - dims[0] / 2
            self.assertGreater(aperture, tiers[1][1])
            self.assertLess(aperture, tiers[2][1])
            self.assertLess(
                pos[2] + dims[2] / 2, c.center[2] + tiers[2][0] - tiers[2][2] / 2
            )

    def test_invalid_part_rejected(self):
        for kwargs in (
            {"mass": 0},
            {"diameter": float("nan")},
            {"slot": 8},
            {"friction": -1},
        ):
            with self.assertRaises(ValueError):
                Cabinet(**kwargs)
