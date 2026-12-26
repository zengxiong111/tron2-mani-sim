"""Shared DACH model preparation for externally owned Isaac Lab scenes.

Kit dependencies are imported only when placing a model on a live stage.
"""

from xml.etree import ElementTree as ET

import numpy as np

from ..protocol import NAMES
from ..reset import arm_limits
from .isaac import robot_xml


FINGERS = ("finger_L", "finger_R")


def weld_head(root):
    """Use the zero-pose link transforms and remove both head DOFs and their inputs."""
    for parent in root.iter():
        for child in list(parent):
            if ((child.tag == "joint" and child.get("name") in NAMES[14:])
                    or child.get("joint") in NAMES[14:]):
                parent.remove(child)


def add_fingers(root):
    """Add two small independent slide drives as host-owned gripper DOFs.

    These drives let the host check that external controls survive each step.
    """
    for side, name in zip(("L", "R"), FINGERS):
        wrist = root.find(f".//body[@name='wrist_roll_{side}_Link']")
        body = ET.SubElement(wrist, "body", name=name + "_body", pos="-0.0317 0 -0.13")
        ET.SubElement(body, "inertial", pos="0 0 0", mass="0.002", diaginertia="1e-6 1e-6 1e-6")
        ET.SubElement(body, "joint", name=name, type="slide", axis="1 0 0",
                      range="-0.02 0.02", stiffness="4", damping="0.2")
        ET.SubElement(body, "geom", type="box", size="0.004 0.005 0.012", contype="0", conaffinity="0")
        ET.SubElement(root.find("actuator"), "motor", name=name + "_motor", joint=name,
                      ctrllimited="true", ctrlrange="-1 1", gear="1")


def prepare_model(xml, source, fixed_head=False):
    """Stage a private DACH MJCF and return protocol names, position, speed and effort limits.

    Pass pathlib paths to the original model and to a distinct file in an
    empty working directory. The caller owns the generated XML and meshes.
    """
    if xml.resolve() == source.resolve():
        raise ValueError("use a private output file, separate from the original MJCF")
    robot_xml(xml, source, mobile=False)
    tree = ET.parse(source)
    root = tree.getroot()
    if root.find("compiler").get("angle") != "radian":
        raise ValueError("expected joint limits in radians")
    joints = {e.get("name"): e.get("range").split() for e in root.findall("worldbody//joint")}
    position, speed = arm_limits([joints[k] for k in NAMES], xml)
    motors = {e.get("joint"): e.get("ctrlrange").split() for e in root.findall("actuator/motor")}
    names = NAMES[:14] if fixed_head else NAMES
    effort = np.array([motors[k] for k in names], dtype=float)
    if fixed_head:
        weld_head(root)
    add_fingers(root)
    tree.write(source, encoding="utf-8", xml_declaration=True)
    return names, position[:len(names)], None if speed is None else speed[:len(names)], effort


ANCHOR = "/joints/rootJoint_base_Link"


def import_dach(source, prim_path, translation, orientation):
    """Import the staged model into an active Kit stage at a fixed world pose (xyz, wxyz).

    Enable the MJCF importer in Kit first. Pass the XML staged by prepare_model,
    which is rewritten with the requested pose. The caller owns physics.
    """
    import omni.kit.commands
    import omni.usd
    from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics

    stage = omni.usd.get_context().get_stage()
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
    tree = ET.parse(source)
    base = tree.find("worldbody/body[@name='base_Link']")
    base.set("pos", " ".join(map(str, translation)))
    base.set("quat", " ".join(map(str, orientation)))
    tree.write(source, encoding="utf-8", xml_declaration=True)
    ok, importer = omni.kit.commands.execute("MJCFCreateImportConfig")
    if not ok:
        raise RuntimeError("MJCFCreateImportConfig failed")
    importer.set_fix_base(True)
    importer.set_import_inertia_tensor(True)
    importer.set_create_physics_scene(False)
    importer.set_self_collision(False)
    importer.set_import_sites(False)
    importer.set_default_drive_strength(0.)
    ok, _ = omni.kit.commands.execute("MJCFCreateAsset", mjcf_path=str(source),
                                      import_config=importer, prim_path=prim_path)
    if not ok or not stage.GetPrimAtPath(prim_path + "/base_Link").IsValid():
        raise RuntimeError("DACH MJCF import failed")
    # The importer puts the base link at the fixture transform but
    # authors the world side of its weld at the origin.
    anchor = UsdPhysics.FixedJoint.Get(stage, prim_path + ANCHOR)
    if not anchor or not anchor.GetBody1Rel().GetTargets():
        raise RuntimeError("missing DACH world anchor")
    anchor.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, translation)))
    anchor.CreateLocalRot0Attr().Set(Gf.Quatf(*map(float, orientation)))
    # Include the world joint in the articulation. A root API on the
    # rigid link alone leaves a floating base with an external constraint.
    body = stage.GetPrimAtPath(anchor.GetBody1Rel().GetTargets()[0])
    body.RemoveAPI(UsdPhysics.ArticulationRootAPI)
    body.RemoveAPI(PhysxSchema.PhysxArticulationAPI)
    UsdPhysics.ArticulationRootAPI.Apply(anchor.GetPrim())
    PhysxSchema.PhysxArticulationAPI.Apply(anchor.GetPrim()).CreateEnabledSelfCollisionsAttr(False)
    return stage.GetPrimAtPath(prim_path)
