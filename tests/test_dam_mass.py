"""Offline chassis audit, including the welded Isaac lower assembly."""

import os
import unittest
from importlib.util import find_spec
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

from examples.audit_dam import audit
from tron2_sim.backends import MODEL_XML
from tron2_sim.oem_dynamics import build_oem_scene
from tron2_sim.oem_gripper import DEFAULT_ROOT
from tron2_sim.oem_mobile import _set_chassis_mass

DAM = Path(os.environ.get("DAM_XML", MODEL_XML["dam"]))


class MassTests(unittest.TestCase):
    def test_density_and_repeat(self):
        tree = ET.fromstring(
            '<body><inertial mass="10" diaginertia="2 3 4"/><body><inertial mass="2"/></body></body>'
        )
        for invalid in (True, "52", float("nan"), float("inf"), 2, -5):
            with self.assertRaises((TypeError, ValueError)):
                _set_chassis_mass(tree, invalid)
        for _ in range(2):
            _set_chassis_mass(tree, 22)
            self.assertEqual(tree.find("inertial").get("mass"), "20.0")
            self.assertEqual(tree.find("inertial").get("diaginertia"), "4.0 6.0 8.0")
            self.assertEqual(tree.find("body/inertial").get("mass"), "2")

    def test_require_dam(self):
        with self.assertRaisesRegex(ValueError, "requires DAM"):
            build_oem_scene(chassis_mass_kg=52)


@unittest.skipUnless(
    find_spec("mujoco")
    and DAM.is_file()
    and (DEFAULT_ROOT / "mujoco_meshes.json").is_file(),
    "requires MuJoCo and OEM assets",
)
class AssemblyTests(unittest.TestCase):
    def test_compiled(self):
        a, _ = build_oem_scene(dam_xml=DAM)
        b, _ = build_oem_scene(dam_xml=DAM, chassis_mass_kg=52.5)
        before, after = (audit(x.model) for x in [a, b])
        self.assertAlmostEqual(before["chassis_mass_kg"], 16.4041144)
        self.assertAlmostEqual(after["chassis_mass_kg"], 52.5)
        for report in (before, after):
            self.assertAlmostEqual(report["wheelbase_mm"], 388)
            self.assertAlmostEqual(report["track_mm"], 338)
            self.assertAlmostEqual(report["lift_stand_only_kg"], 31.316)
            self.assertTrue(
                np.all(np.linalg.eigvalsh(report["inertia_at_com_kg_m2"]) > 0)
            )
        np.testing.assert_array_equal(
            np.where(a.model.body_mass != b.model.body_mass)[0],
            [a.model.body("chassis_Link").id],
        )
        self.assertAlmostEqual(a.drive.controller._weight, b.drive.controller._weight)

    @unittest.skipUnless(find_spec("pxr"), "requires usd-core")
    def test_usd_total(self):
        from tempfile import TemporaryDirectory

        from pxr import Usd, UsdPhysics

        from tron2_sim.backends.isaac_oem import export_isaac_oem

        with TemporaryDirectory() as directory:
            path = Path(directory) / "robot.usdc"
            export_isaac_oem(path, DAM, chassis_mass_kg=52.5)
            stage = Usd.Stage.Open(str(path))
            total = sum(
                UsdPhysics.MassAPI(p).GetMassAttr().Get()
                for p in stage.Traverse()
                if p.GetName().startswith(("wheel_", "steering_", "lift_stand_"))
                and p.HasAPI(UsdPhysics.MassAPI)
            )
            self.assertAlmostEqual(total, 52.5 + 31.316, places=4)
