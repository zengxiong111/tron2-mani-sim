"""Offline USD composition and geometry checks. No Isaac app, VM or SDK."""

import os
import tempfile
import unittest
from importlib.util import find_spec
from pathlib import Path
from unittest.mock import patch

import numpy as np

from tron2_sim.backends import MODEL_XML
from tron2_sim.cabinet import Cabinet
from tron2_sim.mobile import MOBILE_NAMES
from tron2_sim.oem_gripper import DEFAULT_ROOT
from tron2_sim.oem_runtime import PREPARE
from tron2_sim.protocol import NAMES

DAM = Path(os.environ.get("DAM_XML", MODEL_XML["dam"]))
ROOT = "/World/Robot"
JAWS = tuple(f"grasper_{s}_jaw_{f}" for s in "LR" for f in ("left", "right"))


@unittest.skipUnless(
    find_spec("pxr")
    and find_spec("mujoco")
    and DAM.is_file()
    and (DEFAULT_ROOT / "mujoco_meshes.json").is_file(),
    "requires usd-core, MuJoCo, DAM XML and OEM grasper assets",
)
class IsaacOEMTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from pxr import Usd, UsdGeom

        from examples.cabinet_usd import export
        from tron2_sim.backends.isaac_oem import export_isaac_oem

        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        folder = Path(tmp.name)
        with patch.dict(os.environ, TRON2_CAMERA_BUNDLE="nominal"):
            export_isaac_oem(folder / "robot.usdc", DAM)
        export(folder, Cabinet(mass=0.5, friction=0.25))
        cls.stage = Usd.Stage.CreateInMemory()
        UsdGeom.SetStageUpAxis(cls.stage, "Z")
        UsdGeom.SetStageMetersPerUnit(cls.stage, 1.0)
        for path, name in [(ROOT, "robot"), ("/World/Rack", "cabinet")]:
            prim = cls.stage.DefinePrim(path, "Xform")
            prim.GetReferences().AddReference(str(folder / f"{name}.usdc"))
        cls.xforms = UsdGeom.XformCache()

    def test_floating_robot_and_independent_part(self):
        from pxr import UsdPhysics as P

        bodies = [p for p in self.stage.Traverse() if p.HasAPI(P.RigidBodyAPI)]
        roots = [p for p in bodies if p.HasAPI(P.ArticulationRootAPI)]
        self.assertEqual([str(p.GetPath()) for p in roots], [ROOT + "/base_Link"])
        self.assertEqual(len(bodies), 28 + 1)
        for body in bodies:
            self.assertFalse(P.RigidBodyAPI(body).GetKinematicEnabledAttr().Get())
            self.assertGreater(P.MassAPI(body).GetMassAttr().Get(), 0)
        puck = self.stage.GetPrimAtPath("/World/Rack/Puck")
        self.assertTrue(puck.HasAPI(P.RigidBodyAPI))
        self.assertAlmostEqual(P.MassAPI(puck).GetMassAttr().Get(), 0.5)
        np.testing.assert_allclose(
            self.xforms.GetLocalToWorldTransform(puck).ExtractTranslation(),
            [0.47, 0.14, 0.747],
        )
        self.assertEqual(sum(p.HasAPI(P.CollisionAPI) for p in puck.GetChildren()), 3)
        for tier in puck.GetChildren():
            (material,) = tier.GetRelationship("material:binding:physics").GetTargets()
            surface = P.MaterialAPI(self.stage.GetPrimAtPath(material))
            self.assertAlmostEqual(surface.GetStaticFrictionAttr().Get(), 0.25)
            self.assertAlmostEqual(surface.GetDynamicFrictionAttr().Get(), 0.25)
        robot = [p for p in self.stage.Traverse() if p.GetPath().HasPrefix(ROOT)]
        self.assertEqual(sum(p.HasAPI(P.CollisionAPI) for p in robot), 40)
        self.assertEqual(sum(p.IsA(P.RevoluteJoint) for p in robot), 22)
        self.assertEqual(sum(p.IsA(P.PrismaticJoint) for p in robot), 5)

    def test_visual_finishes_and_physics_materials(self):
        from pxr import UsdGeom, UsdPhysics, UsdShade

        finishes = {}
        for p in self.stage.Traverse():
            if not p.GetPath().HasPrefix(ROOT) or not p.IsA(UsdGeom.Gprim):
                continue
            shape = UsdGeom.Gprim(p)
            binding = UsdShade.MaterialBindingAPI(p)
            if p.HasAPI(UsdPhysics.CollisionAPI):
                material, _ = binding.ComputeBoundMaterial("physics")
                self.assertEqual(str(material.GetPath()), ROOT + "/contact")
                self.assertEqual(shape.ComputeVisibility(), "invisible")
                continue
            self.assertNotEqual(shape.ComputeVisibility(), "invisible")
            material, _ = binding.ComputeBoundMaterial()
            shader, _, _ = material.ComputeSurfaceSource()
            self.assertEqual(shader.GetIdAttr().Get(), "UsdPreviewSurface")
            (rgb,) = shape.GetDisplayColorAttr().Get()
            np.testing.assert_allclose(rgb, shader.GetInput("diffuseColor").Get())
            finishes[p.GetCustomDataByKey("tron2:source")] = (
                material.GetPrim().GetName()
            )
        for source, name in {
            "base_Link": "WarmWhite",
            "head_pitch_Link": "WarmWhite",
            "d455_housing": "Sensor",
            "d405_housing_L": "Aluminum",
            "d405_housing_R": "Aluminum",
            "d405_bracket_L": "BlackMetal",
            "d405_bracket_R": "BlackMetal",
            "elbow_L_Link": "Graphite",
            "chassis_Link": "Blue",
            "lift_stand_Link": "WarmWhite",
            "wheel_R_F_Link": "Rubber",
            "grasper_L_jaw_left_Link": "BlackMetal",
        }.items():
            self.assertEqual(finishes[source], name)

    def test_both_wrist_assemblies_are_rigid_children(self):
        from pxr import UsdGeom, UsdPhysics

        for side in "LR":
            link = self.stage.GetPrimAtPath(f"{ROOT}/wrist_roll_{side}_Link")
            sources = {
                p.GetCustomDataByKey("tron2:source"): p for p in link.GetChildren()
            }
            for key in ("D405_", "plate_"):
                box = sources[key + side]
                self.assertTrue(box.IsA(UsdGeom.Cube))
                self.assertTrue(box.HasAPI(UsdPhysics.CollisionAPI))
            for key, faces in (("housing", 952), ("bracket", 1508)):
                part = sources[f"d405_{key}_{side}"]
                self.assertFalse(part.HasAPI(UsdPhysics.RigidBodyAPI))
                self.assertFalse(part.HasAPI(UsdPhysics.CollisionAPI))
                if part.IsA(UsdGeom.Mesh):
                    triangles = UsdGeom.Mesh(part).GetFaceVertexCountsAttr().Get()
                    self.assertEqual(len(triangles), faces)
                    for i in range(2):
                        self.assertTrue(
                            sources[f"d405_glass_{side}_{i}"].IsA(UsdGeom.Cylinder)
                        )
                else:
                    self.assertTrue(part.IsA(UsdGeom.Cube))

    def test_joint_frames_reconstruct_prepare_and_open_hands(self):
        from pxr import Gf
        from pxr import UsdPhysics as P

        def frame(joint, side):
            (body,) = joint.GetRelationship(f"physics:body{side}").GetTargets()
            world = self.xforms.GetLocalToWorldTransform(self.stage.GetPrimAtPath(body))
            pos = joint.GetAttribute(f"physics:localPos{side}").Get()
            rot = joint.GetAttribute(f"physics:localRot{side}").Get()
            # Gf matrices transform row vectors.
            return (
                body,
                np.array(world.Transform(Gf.Vec3d(pos))),
                np.array(Gf.Matrix3d(Gf.Quatd(rot))) @ np.array(world)[:3, :3],
            )

        expected = dict(zip(NAMES[:14], PREPARE))
        expected.update(dict.fromkeys(MOBILE_NAMES, 0.0))
        expected.update({name + "_Joint": 0.035127666 for name in JAWS})
        joints = {p.GetName(): p for p in self.stage.Traverse() if p.IsA(P.Joint)}
        self.assertEqual(set(joints), set(expected))
        parents = {}
        for name, joint in joints.items():
            parent, pos0, r0 = frame(joint, 0)
            child, pos1, r1 = frame(joint, 1)
            self.assertNotIn(child, parents)
            parents[child] = parent
            self.assertEqual(joint.GetAttribute("physics:axis").Get(), "Z")
            delta = r0 @ (pos1 - pos0)
            rot = r0 @ r1.T
            if joint.IsA(P.RevoluteJoint):
                np.testing.assert_allclose(delta, 0, atol=1e-6)
                np.testing.assert_allclose(rot[:, 2], [0, 0, 1], atol=1e-5)
                q = np.arctan2(rot[1, 0], rot[0, 0])
            else:
                np.testing.assert_allclose(rot, np.eye(3), atol=1e-6)
                np.testing.assert_allclose(delta[:2], 0, atol=1e-6)
                q = delta[2]
            # Single-precision orient ops lose several microradians when
            # XformCache composes small shoulder rotations.
            tol = 1e-5 if joint.IsA(P.RevoluteJoint) else 1e-6
            self.assertAlmostEqual(q, expected[name], delta=tol, msg=name)
        for child, body in parents.items():
            visited = {child}
            while body in parents:
                self.assertNotIn(body, visited)
                visited.add(body)
                body = parents[body]
            self.assertEqual(str(body), ROOT + "/base_Link")

    def test_jaw_collision_gaps_in_wrist_frame(self):
        from pxr import UsdPhysics as P

        for side in "LR":
            wrist = self.stage.GetPrimAtPath(f"{ROOT}/wrist_roll_{side}_Link")
            inverse = self.xforms.GetLocalToWorldTransform(wrist).GetInverse()
            gap = 0.0
            for sign, finger in [(1, "left"), (-1, "right")]:
                name = f"grasper_{side}_jaw_{finger}"
                body = self.stage.GetPrimAtPath(f"{ROOT}/{name}_Link")
                (shape,) = [p for p in body.GetChildren() if p.HasAPI(P.CollisionAPI)]
                self.assertEqual(
                    P.MeshCollisionAPI(shape).GetApproximationAttr().Get(), "convexHull"
                )
                transform = np.asarray(
                    self.xforms.GetLocalToWorldTransform(shape) * inverse
                )
                v = np.asarray(shape.GetAttribute("points").Get())
                gap += np.min(sign * (v @ transform[:3, 1] + transform[3, 1]))
                slide = P.PrismaticJoint.Get(self.stage, f"{ROOT}/joints/{name}_Joint")
                self.assertEqual(slide.GetLowerLimitAttr().Get(), 0)
                self.assertAlmostEqual(slide.GetUpperLimitAttr().Get(), 0.035127666)
                axis = slide.GetLocalRot0Attr().Get().Transform((0, 0, 1))
                np.testing.assert_allclose(axis, [0, sign, 0], atol=1e-6)
            self.assertAlmostEqual(gap, 0.078043325, delta=1e-6)
            self.assertAlmostEqual(
                gap - 2 * slide.GetUpperLimitAttr().Get(), 0.007787993, delta=1e-6
            )
