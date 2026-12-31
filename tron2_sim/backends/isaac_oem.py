"""Export a free-base DAM articulation for Isaac Sim using offline USD and MuJoCo.

The parallel jaw pads retain the OEM meshes. Four independent slides replace
the closed linkages for PhysX. Cranks and nuts stay in the open pose, merged
into the wrist. Sliding at the fully open axial position omits up to 4.68 mm
of axial extension and differs by up to 0.67 mm in gap at equal command
fraction over the OEM 0 to 0.72 rad crank range.

The default prim is /Robot. Its floating root is /Robot/base_Link. Set the
two slides on each hand to equal positive distances to open it. Joint drives,
the floor and external objects are supplied by the consuming scene.
"""

from pathlib import Path

import mujoco as mj
import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

from ..mobile import MOBILE_NAMES
from ..oem_dynamics import build_oem_scene
from ..oem_runtime import PREPARE
from ..protocol import NAMES
from ..reset import ResetSpec
from . import MODEL_XML

# Projected travel of each pad between the two OEM crank stops, in metres.
JAW_TRAVEL = 0.03512766598936677
JAWS = {
    f"grasper_{s}_jaw_{f}_Link": sign
    for s in "LR"
    for f, sign in (("left", 1), ("right", -1))
}

# Illustrative finishes in linear RGB, metallic, roughness. The OEM STL files
# contain geometry only. Physical friction belongs to the separate colliders.
_FINISHES = {
    "Aluminum": ((0.75, 0.78, 0.81), 0.48, 0.34),
    "WarmWhite": ((0.84, 0.815, 0.755), 0.06, 0.36),
    "Graphite": ((0.065, 0.079, 0.105), 0.42, 0.32),
    "Blue": ((0.022, 0.19, 0.53), 0.20, 0.30),
    "Rubber": ((0.012, 0.015, 0.019), 0.0, 0.78),
    "BlackMetal": ((0.032, 0.042, 0.055), 0.68, 0.29),
    "Sensor": ((0.013, 0.021, 0.033), 0.16, 0.24),
}


def _finish(link, geom):
    # Use the original link before merging the head and chassis into their
    # respective parent bodies. The camera housing has its own finish.
    if geom.startswith("d405_housing_"):
        return "Aluminum"
    if geom.startswith("d405_bracket_"):
        return "BlackMetal"
    if geom.startswith(("d455_housing", "d405_glass_")) or link.startswith(
        ("lidar_", "chassis_camera_", "d455_")
    ):
        return "Sensor"
    if link.startswith("grasper_"):
        return "BlackMetal"
    if link.startswith("wheel_"):
        return "Rubber"
    if link in ("chassis_Link", "lift_platform_Link"):
        return "Blue"
    if link.startswith(("proximal_roll_", "elbow_", "wrist_pitch_", "wrist_roll_")):
        return "Graphite"
    return "WarmWhite"


def _visual_materials(stage):
    UsdGeom.Scope.Define(stage, "/Robot/Looks")
    materials = {}
    for name, (rgb, metallic, roughness) in _FINISHES.items():
        path = f"/Robot/Looks/{name}"
        material = UsdShade.Material.Define(stage, path)
        shader = UsdShade.Shader.Define(stage, path + "/Surface")
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(
            Gf.Vec3f(*rgb)
        )
        shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
        output = shader.CreateOutput("surface", Sdf.ValueTypeNames.Token)
        material.CreateSurfaceOutput().ConnectToSource(output)
        materials[name] = material
    return materials


def _quat(rot):
    q = np.empty(4)
    mj.mju_mat2Quat(q, np.ascontiguousarray(rot).reshape(9))
    return Gf.Quatf(*map(float, q))


def _vec(x):
    return Gf.Vec3f(*map(float, x))


def _pose(geom, pos, rot):
    geom.AddTranslateOp().Set(Gf.Vec3d(*map(float, pos)))
    geom.AddOrientOp(UsdGeom.XformOp.PrecisionFloat).Set(_quat(rot))


def _attr(prim, key, val, kind=Sdf.ValueTypeNames.Float):
    prim.CreateAttribute(key, kind, custom=False).Set(val)


def _inertia(prim, m, d, i, parts):
    """Merge all welded links using their full inertia tensors."""
    api = UsdPhysics.MassAPI.Apply(prim)
    R = d.xmat[i].reshape(3, 3)
    coords = (d.xipos[parts] - d.xpos[i]) @ R
    masses = m.body_mass[parts]
    com = np.average(coords, weights=masses, axis=0)
    tensor = np.zeros((3, 3))
    for b, r, mass in zip(parts, coords - com, masses):
        Q = R.T @ d.ximat[b].reshape(3, 3)
        tensor += Q @ np.diag(m.body_inertia[b]) @ Q.T + mass * (
            (r @ r) * np.eye(3) - np.outer(r, r)
        )
    diag, axes = np.linalg.eigh(tensor)
    if np.linalg.det(axes) < 0:
        axes[:, 0] *= -1
    api.CreateMassAttr(float(masses.sum()))
    api.CreateCenterOfMassAttr(_vec(com))
    api.CreateDiagonalInertiaAttr(_vec(diag))
    api.CreatePrincipalAxesAttr(_quat(axes))


def _shape(stage, m, d, i, g, material, looks):
    coll = bool(m.geom_contype[g])
    path = f"/Robot/{m.body(i).name}/{'collision' if coll else 'visual'}_{g}"
    kind = m.geom_type[g]
    if kind == mj.mjtGeom.mjGEOM_MESH:
        mesh = m.geom_dataid[g]
        shape = UsdGeom.Mesh.Define(stage, path)
        v = m.mesh_vert[
            m.mesh_vertadr[mesh] : m.mesh_vertadr[mesh] + m.mesh_vertnum[mesh]
        ]
        f = m.mesh_face[
            m.mesh_faceadr[mesh] : m.mesh_faceadr[mesh] + m.mesh_facenum[mesh]
        ]
        shape.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(v))
        shape.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(f.ravel()))
        shape.CreateFaceVertexCountsAttr(
            Vt.IntArray.FromNumpy(np.full(len(f), 3, np.int32))
        )
        shape.CreateSubdivisionSchemeAttr("none")
        shape.CreateExtentAttr([_vec(v.min(axis=0)), _vec(v.max(axis=0))])
        if coll:
            UsdPhysics.MeshCollisionAPI.Apply(shape.GetPrim()).CreateApproximationAttr(
                "convexHull"
            )
    elif kind == mj.mjtGeom.mjGEOM_CYLINDER:
        shape = UsdGeom.Cylinder.Define(stage, path)
        shape.CreateRadiusAttr(float(m.geom_size[g, 0]))
        shape.CreateHeightAttr(float(m.geom_size[g, 1] * 2))
        shape.CreateAxisAttr("Z")
    elif kind == mj.mjtGeom.mjGEOM_BOX:
        shape = UsdGeom.Cube.Define(stage, path)
        shape.CreateSizeAttr(1.0)
    else:
        raise ValueError(f"Unsupported geom {g}: {kind}")
    R = d.xmat[i].reshape(3, 3)
    _pose(shape, R.T @ (d.geom_xpos[g] - d.xpos[i]), R.T @ d.geom_xmat[g].reshape(3, 3))
    if kind == mj.mjtGeom.mjGEOM_BOX:
        shape.AddScaleOp().Set(_vec(2 * m.geom_size[g]))
    if coll:
        p = shape.GetPrim()
        if m.geom(g).name:
            p.SetCustomDataByKey("tron2:source", m.geom(g).name)
        UsdPhysics.CollisionAPI.Apply(p)
        p.AddAppliedSchema("PhysxCollisionAPI")
        _attr(p, "physxCollision:contactOffset", 0.001)
        _attr(p, "physxCollision:restOffset", 0.0)
        UsdShade.MaterialBindingAPI.Apply(p).Bind(material, materialPurpose="physics")
        shape.MakeInvisible()
    else:
        link = m.body(m.geom_bodyid[g]).name
        geom = m.geom(g).name
        name = _finish(link, geom)
        shape.GetPrim().SetCustomDataByKey("tron2:source", geom or link)
        shape.CreateDisplayColorAttr([_vec(_FINISHES[name][0])])
        UsdShade.MaterialBindingAPI.Apply(shape.GetPrim()).Bind(looks[name])


def _joint(stage, m, d, zero, parent, i):
    """Map a local MuJoCo axis to USD Z with coincident frames at q=0."""
    name = m.body(i).name
    if name in JAWS:
        key = name.replace("_Link", "_Joint")
        axis = np.array([0.0, float(JAWS[name]), 0.0])
        A = d.xmat[parent].reshape(3, 3).T
        rel = A @ d.xmat[i].reshape(3, 3)
        opened = A @ (d.xpos[i] - d.xpos[parent])
        closed = zero.xmat[parent].reshape(3, 3).T @ (zero.xpos[i] - zero.xpos[parent])
        travel = (opened - closed) @ rel @ axis
        if not np.isclose(travel, JAW_TRAVEL, rtol=0, atol=1e-7):
            raise ValueError(f"Unexpected OEM pad travel for {name}: {travel}")
        pos = opened - rel @ axis * JAW_TRAVEL
        anchor = np.zeros(3)
        angular = False
        lo, hi = 0.0, JAW_TRAVEL
        armature = 0.0
    else:
        j = m.body_jntadr[i]
        key = m.joint(j).name
        A = zero.xmat[parent].reshape(3, 3).T
        rel = A @ zero.xmat[i].reshape(3, 3)
        axis = m.jnt_axis[j]
        anchor = m.jnt_pos[j]
        pos = A @ (zero.xpos[i] - zero.xpos[parent]) + rel @ anchor
        angular = m.jnt_type[j] == mj.mjtJoint.mjJNT_HINGE
        lo, hi = m.jnt_range[j] if m.jnt_limited[j] else (-np.inf, np.inf)
        if angular:
            lo, hi = np.rad2deg([lo, hi])
        armature = m.dof_armature[m.jnt_dofadr[j]]
    cls = UsdPhysics.RevoluteJoint if angular else UsdPhysics.PrismaticJoint
    joint = cls.Define(stage, f"/Robot/joints/{key}")
    joint.CreateBody0Rel().SetTargets([f"/Robot/{m.body(parent).name}"])
    joint.CreateBody1Rel().SetTargets([f"/Robot/{name}"])
    joint.CreateAxisAttr("Z")
    q = np.empty(4)
    mj.mju_quatZ2Vec(q, axis)
    mat = np.empty(9)
    mj.mju_quat2Mat(mat, q)
    joint.CreateLocalRot0Attr(_quat(rel @ mat.reshape(3, 3)))
    joint.CreateLocalRot1Attr(Gf.Quatf(*map(float, q)))
    joint.CreateLocalPos0Attr(_vec(pos))
    joint.CreateLocalPos1Attr(_vec(anchor))
    # The DAM MJCF encodes continuous steering and wheel axes with enormous
    # numerical stops. PhysX uses unlimited revolute joints for these axes.
    if not key.startswith(("wheel_", "steering_")) and np.isfinite([lo, hi]).all():
        joint.CreateLowerLimitAttr(float(lo))
        joint.CreateUpperLimitAttr(float(hi))
    if armature:
        joint.GetPrim().AddAppliedSchema("PhysxJointAPI")
        _attr(joint.GetPrim(), "physxJoint:armature", float(armature))


def export_isaac_oem(out, dam_xml=MODEL_XML["dam"], *, chassis_mass_kg=None):
    """Write the robot only, in metres and kilograms, without joint drives."""
    adapter, _ = build_oem_scene(dam_xml=dam_xml, chassis_mass_kg=chassis_mass_kg)
    m, d = adapter.model, adapter.data
    adapter.set_initial_state(ResetSpec(arm_q=PREPARE, head_q=adapter.fixed_head))
    mj.mj_forward(m, d)
    zero = mj.MjData(m)
    mj.mj_forward(m, zero)
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, "Z")
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/Robot").GetPrim())
    UsdGeom.Scope.Define(stage, "/Robot/joints")
    looks = _visual_materials(stage)
    mat = UsdShade.Material.Define(stage, "/Robot/contact")
    api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    api.CreateStaticFrictionAttr(1.0)
    api.CreateDynamicFrictionAttr(1.0)
    api.CreateRestitutionAttr(0.0)
    base = m.body("base_Link").id
    owner = {base: base}
    parents = {}
    active = set(NAMES[:14]) | set(MOBILE_NAMES)
    for i in range(base + 1, m.nbody):
        parent = m.body_parentid[i]
        if parent not in owner:
            continue
        owner[i] = owner[parent]
        if m.body(i).name in JAWS or (
            m.body_jntnum[i] and m.joint(m.body_jntadr[i]).name in active
        ):
            parents[i] = owner[parent]
            owner[i] = i
    if len(parents) != len(active) + len(JAWS):
        raise ValueError("DAM joint tree is incomplete")
    for i in [base, *parents]:
        body = UsdGeom.Xform.Define(stage, f"/Robot/{m.body(i).name}")
        _pose(body, d.xpos[i], d.xmat[i].reshape(3, 3))
        p = body.GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(p)
        if i == base:
            UsdPhysics.ArticulationRootAPI.Apply(p)
            p.AddAppliedSchema("PhysxArticulationAPI")
            _attr(
                p,
                "physxArticulation:enabledSelfCollisions",
                False,
                Sdf.ValueTypeNames.Bool,
            )
            _attr(
                p,
                "physxArticulation:solverPositionIterationCount",
                16,
                Sdf.ValueTypeNames.Int,
            )
            _attr(
                p,
                "physxArticulation:solverVelocityIterationCount",
                4,
                Sdf.ValueTypeNames.Int,
            )
        parts = [b for b, o in owner.items() if o == i]
        _inertia(p, m, d, i, parts)
        for b in parts:
            for g in range(m.body_geomadr[b], m.body_geomadr[b] + m.body_geomnum[b]):
                _shape(stage, m, d, i, g, mat, looks)
    for i, parent in parents.items():
        _joint(stage, m, d, zero, parent, i)
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    if not stage.GetRootLayer().Export(str(out)):
        raise OSError(out)
    return out
