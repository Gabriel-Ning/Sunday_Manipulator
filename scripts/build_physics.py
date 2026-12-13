"""Export a fixed-base MJCF and an Isaac-compatible USD Physics articulation."""
import math
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, Vt
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
URDF = ROOT / "urdf/sunday.urdf"
SCOPE = "/Sunday"


def numbers(values):
    return " ".join(f"{n:.12g}" for n in values)


def origin(element):
    xyz = np.fromstring(element.get("xyz", "0 0 0"), sep=" ")
    rot = Rotation.from_euler("xyz", np.fromstring(element.get("rpy", "0 0 0"), sep=" "))
    return xyz, rot


def quat(rotation):
    return rotation.as_quat(scalar_first=True)


def gfquat(rotation):
    w, x, y, z = quat(rotation)
    return Gf.Quatf(float(w), Gf.Vec3f(x, y, z))


def vec(values):
    return Gf.Vec3f(*map(float, values))


def usdmesh(stage, path, mesh):
    prim = UsdGeom.Mesh.Define(stage, path)
    prim.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(mesh.vertices.astype("float32")))
    prim.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(mesh.faces.astype("int32").ravel()))
    prim.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(mesh.faces), 3, dtype="int32")))
    prim.CreateSubdivisionSchemeAttr("none")
    prim.CreateExtentAttr([vec(v) for v in mesh.bounds])
    return prim


def build(full=False):
    stem = "sunday_full" if full else "sunday"
    source = ET.parse(ROOT / "urdf" / (stem + ".urdf"))
    links = {link.get("name"): link for link in source.findall("link")}
    mj = ET.Element("mujoco", model="Sunday")
    make = ET.SubElement
    make(mj, "compiler", angle="radian", meshdir="../meshes", inertiafromgeom="false")
    make(mj, "option", timestep="0.002", integrator="implicitfast")
    assets = make(mj, "asset")
    world = make(mj, "worldbody")
    actuators = make(mj, "actuator")

    stage = Usd.Stage.CreateNew(str(ROOT / "usd" / (stem + ".usdc")))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1)
    top = UsdGeom.Xform.Define(stage, SCOPE)
    stage.SetDefaultPrim(top.GetPrim())
    UsdGeom.Scope.Define(stage, SCOPE + "/Joints")
    fixed = UsdPhysics.FixedJoint.Define(stage, SCOPE + "/Joints/world_fixed")
    fixed.CreateBody1Rel().SetTargets([SCOPE + "/base_link"])
    UsdPhysics.ArticulationRootAPI.Apply(fixed.GetPrim())

    # Author the Isaac extension schema by name so exporting needs only OpenUSD.
    root_prim = fixed.GetPrim()
    root_prim.AddAppliedSchema("PhysxArticulationAPI")
    for key, datatype, value in [
        ("enabledSelfCollisions", Sdf.ValueTypeNames.Bool, False),
        ("solverPositionIterationCount", Sdf.ValueTypeNames.Int, 32),
        ("solverVelocityIterationCount", Sdf.ValueTypeNames.Int, 8),
    ]:
        root_prim.CreateAttribute("physxArticulation:" + key, datatype, custom=False).Set(value)

    def add_link(name, parent, world_pos, world_rot, joint=None):
        link = links[name]
        local_pos, local_rot = (np.zeros(3), Rotation.identity()) if joint is None else origin(joint.find("origin"))
        pos = world_pos + world_rot.apply(local_pos)
        rot = world_rot * local_rot
        body = make(parent, "body", name=name, pos=numbers(local_pos), quat=numbers(quat(local_rot)))
        path = SCOPE + "/" + name
        rigid = UsdGeom.Xform.Define(stage, path)
        rigid.AddTranslateOp().Set(Gf.Vec3d(*pos))
        rigid.AddOrientOp().Set(gfquat(rot))
        UsdPhysics.RigidBodyAPI.Apply(rigid.GetPrim())
        if name.endswith("_camera_housing"):
            # Approximate optical axis toward fingers, with the lens outside the casing.
            forward = np.array([0, 0, .21]) - local_pos
            forward /= np.linalg.norm(forward)
            back = -forward
            right = np.cross([0, 1, 0], back)
            right /= np.linalg.norm(right)
            up = np.cross(back, right)
            lens = forward * .037
            make(body, "camera", name=name[:1] + "_wrist_camera", pos=numbers(lens),
                 xyaxes=numbers(np.r_[right, up]), fovy="60")
            camera = UsdGeom.Camera.Define(stage, path + "/wrist_camera")
            camera.AddTranslateOp().Set(Gf.Vec3d(*lens))
            camera.AddOrientOp().Set(gfquat(Rotation.from_matrix(np.column_stack([right, up, back]))))
            camera.CreateHorizontalApertureAttr(20.955)
            camera.CreateVerticalApertureAttr(15.716)
            camera.CreateFocalLengthAttr(13.61)
            camera.CreateClippingRangeAttr((.01, 10))
        inertia = link.find("inertial")
        mass = inertia.find("mass").get("value")
        center, axes = origin(inertia.find("origin"))
        raw = inertia.find("inertia")
        tensor = np.array([[float(raw.get("i"+"".join(sorted((i,j))))) for j in "xyz"] for i in "xyz"])
        moments, basis = np.linalg.eigh(tensor)
        if np.linalg.det(basis) < 0:
            basis[:,0] *= -1
        axes = axes * Rotation.from_matrix(basis)
        make(body, "inertial", mass=mass, pos=numbers(center), quat=numbers(quat(axes)), diaginertia=numbers(moments))
        mass_api = UsdPhysics.MassAPI.Apply(rigid.GetPrim())
        mass_api.CreateMassAttr(float(mass))
        mass_api.CreateCenterOfMassAttr(vec(center))
        mass_api.CreateDiagonalInertiaAttr(vec(moments))
        mass_api.CreatePrincipalAxesAttr(gfquat(axes))

        visual = link.find("visual")
        color = np.fromstring(visual.find("material/color").get("rgba"), sep=" ")
        for role in ["visual", "collision"]:
            element = link.find(role)
            file = URDF.parent / element.find("geometry/mesh").get("filename")
            offset, orient = origin(element.find("origin"))
            mesh = trimesh.load_mesh(file)
            mesh_name = name + "_" + role
            if role == "collision":
                mesh = mesh.convex_hull
                file = ROOT / "meshes/collision" / (name + ".stl")
                file.parent.mkdir(exist_ok=True)
                mesh.export(file)
            elif len(mesh.faces) > 200000:
                # MuJoCo's STL reader caps facet counts. Its binary MSH format
                # preserves the complete indexed geometry of the larger panels.
                file = ROOT / "meshes/mujoco" / (name + ".msh")
                file.parent.mkdir(exist_ok=True)
                with file.open("wb") as stream:
                    stream.write(struct.pack("<4i", len(mesh.vertices), 0, 0, len(mesh.faces)))
                    stream.write(mesh.vertices.astype("<f4").tobytes())
                    stream.write(mesh.faces.astype("<i4").tobytes())
            make(assets, "mesh", name=mesh_name, file=file.resolve().relative_to(ROOT / "meshes").as_posix())
            options = dict(group="2", contype="0", conaffinity="0", rgba=numbers(color)) if role == "visual" else dict(group="3", contype="1", conaffinity="2")
            make(body, "geom", name=mesh_name, type="mesh", mesh=mesh_name, pos=numbers(offset),
                 quat=numbers(quat(orient)), **options)
            geometry = usdmesh(stage, path + "/" + role, mesh)
            geometry.AddTranslateOp().Set(Gf.Vec3d(*offset))
            geometry.AddOrientOp().Set(gfquat(orient))
            if role == "visual":
                geometry.CreateDisplayColorAttr([vec(color[:3])])
            else:
                geometry.CreatePurposeAttr("guide")
                UsdPhysics.CollisionAPI.Apply(geometry.GetPrim())
                UsdPhysics.MeshCollisionAPI.Apply(geometry.GetPrim()).CreateApproximationAttr("convexHull")

        if joint is not None:
            jname = joint.get("name")
            kind = joint.get("type")
            ujtype = {"fixed": UsdPhysics.FixedJoint, "revolute": UsdPhysics.RevoluteJoint,
                      "prismatic": UsdPhysics.PrismaticJoint}[kind]
            uj = ujtype.Define(stage, SCOPE + "/Joints/" + jname)
            uj.CreateBody0Rel().SetTargets([SCOPE + "/" + joint.find("parent").get("link")])
            uj.CreateBody1Rel().SetTargets([path])
            uj.CreateLocalPos0Attr(vec(local_pos))
            uj.CreateLocalPos1Attr(vec([0,0,0]))
            align = Rotation.identity()
            if kind != "fixed":
                linear = kind == "prismatic"
                axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
                # USD supports positive cardinal axes. Rotate both joint frames for negative Z.
                if axis[2] < -0.999999:
                    align = Rotation.from_rotvec([math.pi,0,0])
                elif not np.allclose(axis, [0, 0, 1]):
                    align = Rotation.align_vectors([axis], [[0, 0, 1]])[0]
                uj.CreateAxisAttr("Z")
                limit = joint.find("limit")
                lo, hi, effort = (float(limit.get(k)) for k in ("lower","upper","effort"))
                scale = 1 if linear else 180/math.pi
                uj.CreateLowerLimitAttr(lo*scale)
                uj.CreateUpperLimitAttr(hi*scale)
                make(body, "joint", name=jname, type="slide" if linear else "hinge", axis=numbers(axis),
                     range=numbers([lo,hi]))
                # Simulation position servos. Manufacturer torso effort values are unspecified (0).
                kp, kd = (8000, 800) if linear else ((450,45) if jname.startswith("joint") else (80,8))
                if name.endswith(("_1", "_2")):
                    kp, kd = 2.5, 0.08
                force = dict(forcerange=numbers([-effort,effort])) if effort > 0 else {}
                make(actuators, "position", name=jname, joint=jname, kp=str(kp), kv=str(kd),
                     ctrlrange=numbers([lo,hi]), **force)
                drive = UsdPhysics.DriveAPI.Apply(uj.GetPrim(),"linear" if linear else "angular")
                drive.CreateTypeAttr("force")
                drive.CreateStiffnessAttr(kp/scale)
                drive.CreateDampingAttr(kd/scale)
                drive.CreateTargetPositionAttr(0)
                if effort > 0:
                    drive.CreateMaxForceAttr(effort)
            uj.CreateLocalRot0Attr(gfquat(local_rot*align))
            uj.CreateLocalRot1Attr(gfquat(align))
        for child in source.findall("joint"):
            if child.find("parent").get("link") == name:
                add_link(child.find("child").get("link"), body, pos, rot, child)

    add_link("base_link", world, np.zeros(3), Rotation.identity())
    ET.indent(mj)
    ET.ElementTree(mj).write(ROOT/"mujoco"/(stem + ".xml"), encoding="utf-8", xml_declaration=True)
    stage.GetRootLayer().Save()


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--full", action="store_true")
    build(parser.parse_args().full)
