"""Compare the distributed files through URDF, MuJoCo and USD readers."""
import math
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from pxr import Usd, UsdGeom, UsdPhysics
from yourdfpy import URDF

from build_physics import ROOT, URDF as SOURCE
from check_mounts import check_mount


def main():
    xml = ET.parse(SOURCE)
    robot = URDF.load(str(SOURCE), build_collision_scene_graph=True, load_collision_meshes=True)
    assert robot.validate()
    assert len(robot.scene.geometry) == len(robot.collision_scene.geometry) == 24
    model = mujoco.MjModel.from_xml_path(str(ROOT / "mujoco/sunday.xml"))
    data = mujoco.MjData(model)
    stage = Usd.Stage.Open(str(ROOT / "usd/sunday.usdc"))
    top = stage.GetDefaultPrim()
    assert UsdGeom.GetStageUpAxis(stage) == "Z" and UsdGeom.GetStageMetersPerUnit(stage) == 1
    assert model.nq == model.nv == model.nu == robot.num_dofs == 19
    assert len(robot.link_map) == 24 and len(robot.joint_map) == 23
    assert sum(p.HasAPI(UsdPhysics.ArticulationRootAPI) for p in stage.Traverse()) == 1
    joints = [j for j in robot.joint_map.values() if j.type != "fixed"]
    link_path = lambda name: top.GetPath().AppendChild(name)
    cache = UsdGeom.XformCache()
    for link in robot.link_map.values():
        prim = stage.GetPrimAtPath(link_path(link.name))
        np.testing.assert_allclose(np.array(cache.GetLocalToWorldTransform(prim)).T,
                                   robot.get_transform(link.name), atol=1e-6)
        assert UsdPhysics.RigidBodyAPI(prim)
        assert UsdPhysics.CollisionAPI(prim.GetChild("collision"))
        assert len(UsdGeom.Mesh(prim.GetChild("visual")).GetPointsAttr().Get()) > 0
        assert math.isclose(UsdPhysics.MassAPI(prim).GetMassAttr().Get(),link.inertial.mass,rel_tol=1e-6)
        for item in [*link.visuals, *link.collisions]:
            assert (SOURCE.parent/item.geometry.mesh.filename).is_file()
    for joint in robot.joint_map.values():
        prim = stage.GetPrimAtPath(top.GetPath().AppendPath("Joints/" + joint.name))
        usd = UsdPhysics.Joint(prim)
        assert usd.GetBody0Rel().GetTargets() == [link_path(joint.parent)]
        assert usd.GetBody1Rel().GetTargets() == [link_path(joint.child)]
        np.testing.assert_allclose(usd.GetLocalPos0Attr().Get(),joint.origin[:3,3],atol=1e-7)
        if joint.type == "fixed":
            assert prim.IsA(UsdPhysics.FixedJoint)
            continue
        linear = joint.type == "prismatic"
        typed = (UsdPhysics.PrismaticJoint if linear else UsdPhysics.RevoluteJoint)(prim)
        assert typed and typed.GetAxisAttr().Get() == "Z"
        np.testing.assert_allclose(usd.GetLocalRot1Attr().Get().Transform((0,0,1)),joint.axis,atol=1e-6)
        limits = np.array([typed.GetLowerLimitAttr().Get(),typed.GetUpperLimitAttr().Get()])
        np.testing.assert_allclose(limits if linear else np.deg2rad(limits), [joint.limit.lower,joint.limit.upper],atol=1e-6)
        np.testing.assert_allclose(model.joint(joint.name).range,[joint.limit.lower,joint.limit.upper])
    for side in ["l","r"]:
        check_mount(xml,side,robot.joint_map[side+"_shoulder_mount"].origin)
    rng = np.random.default_rng(75)
    for pose in range(6):
        cfg = {j.name: rng.uniform(j.limit.lower, j.limit.upper) if pose else 0 for j in joints}
        robot.update_cfg({name: np.float64(value) for name, value in cfg.items()})
        for name,value in cfg.items():
            data.joint(name).qpos[:] = value
        mujoco.mj_forward(model,data)
        for name in robot.link_map:
            mat = robot.get_transform(name)
            body = data.body(name)
            np.testing.assert_allclose(body.xpos,mat[:3,3],atol=2e-7)
            np.testing.assert_allclose(body.xmat.reshape(3,3),mat[:3,:3],atol=2e-7)
    mujoco.mj_resetData(model,data)
    data.actuator("joint1").ctrl[:] = 0.07
    data.actuator("l_joint4").ctrl[:] = 0.2
    data.actuator("r_joint4").ctrl[:] = -0.2
    mujoco.mj_step(model,data,nstep=1000)
    assert np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()
    assert all(w.number == 0 for w in data.warning)
    assert data.joint("l_joint4").qpos[0] > 0.1 and data.joint("r_joint4").qpos[0] < -0.1
    print("PASS: 24 links, 23 joints, 19 DOFs; geometry, mass, limits, FK at 6 poses and 1000 MuJoCo steps")


if __name__ == "__main__":
    main()
