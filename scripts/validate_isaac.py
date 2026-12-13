"""Exercise the shipped USD using Isaac Sim's native PhysX and tensor extensions."""
from pathlib import Path
import numpy as np

ASSET = Path(__file__).resolve().parents[1] / "usd/sunday.usdc"


def validate():
    from omni.physx import get_physx_simulation_interface
    from omni.physics.tensors import create_simulation_view
    from pxr import Usd, UsdGeom, UsdPhysics, UsdUtils

    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    robot = stage.DefinePrim("/World/Robot", "Xform")
    assert robot.GetReferences().AddReference(str(ASSET))
    physics = UsdPhysics.Scene.Define(stage, "/World/Physics")
    physics.CreateGravityDirectionAttr((0, 0, -1))
    physics.CreateGravityMagnitudeAttr(0)  # isolate the servo response
    cache = UsdUtils.StageCache.Get()
    sid = cache.Insert(stage)
    sim = get_physx_simulation_interface()
    sim.attach_stage(sid.ToLongInt())
    try:
        dt = 1 / 500
        def step(index):
            sim.simulate(dt, index * dt)
            sim.fetch_results()
        step(0)
        view = create_simulation_view("numpy", stage_id=sid.ToLongInt())
        articulation = view.create_articulation_view("/World/Robot/base_link")
        assert articulation.count == 1 and articulation.max_dofs == 19
        names = articulation.shared_metatype.dof_names
        targets = np.zeros((1,19), dtype=np.float32)
        indices = np.array([0], dtype=np.uint32)
        for name, value in [("joint1",0.03),("l_joint4",0.15),("r_joint4",-0.15)]:
            targets[0,names.index(name)] = value
        articulation.set_dof_position_targets(targets, indices)
        for i in range(1,1001):
            step(i)
        actual = articulation.get_dof_positions()
        assert np.isfinite(actual).all()
        for name, tol in [("joint1",0.01),("l_joint4",0.04),("r_joint4",0.04)]:
            i = names.index(name)
            assert abs(actual[0,i]-targets[0,i]) < tol, (name, actual[0,i], targets[0,i])
        # Also exercise a typical interactive scene under terrestrial gravity.
        physics.GetGravityMagnitudeAttr().Set(9.81)
        dt = 1 / 60
        for i in range(120):
            sim.simulate(dt, 2.002 + i * dt)
            sim.fetch_results()
        q = articulation.get_dof_positions()
        limits = articulation.get_dof_limits()
        assert np.isfinite(q).all() and np.all(q >= limits[:,:,0] - 0.02) and np.all(q <= limits[:,:,1] + 0.02)
        print("PASS Isaac PhysX: referenced articulation, 19 DOFs, 1000 steps, lift and both arms track targets; 120 gravity steps at 60 Hz", flush=True)
    finally:
        sim.detach_stage()
        cache.Erase(sid)


if __name__ == "__main__":
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": True})
    try:
        validate()
    finally:
        app.close()
