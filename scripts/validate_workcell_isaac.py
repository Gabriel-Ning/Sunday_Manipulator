"""Load the composed workcell into Isaac Sim PhysX and exercise its finger drives."""
from pathlib import Path
import numpy as np


def validate():
    from omni.physx import get_physx_simulation_interface
    from omni.physics.tensors import create_simulation_view
    from pxr import Usd, UsdUtils
    stage = Usd.Stage.Open(str(Path(__file__).resolve().parents[1]/'usd/workcell.usdc'))
    # Exercise the independent carrier rail while all source panels remain in the bin.
    stage.GetPrimAtPath('/workcell/belt_index').GetAttribute('drive:linear:physics:targetPosition').Set(.35)
    cache = UsdUtils.StageCache.Get()
    sid = cache.Insert(stage)
    sim = get_physx_simulation_interface()
    sim.attach_stage(sid.ToLongInt())
    try:
        def step(i):
            sim.simulate(.002,i*.002)
            sim.fetch_results()
        step(0)
        view = create_simulation_view('numpy',stage_id=sid.ToLongInt())
        robot = view.create_articulation_view('/workcell/robot/base_link')
        panel = view.create_rigid_body_view('/workcell/panel*')
        assert robot.count == 1 and panel.count == 8 and robot.max_dofs == 39
        carrier = view.create_rigid_body_view('/workcell/carrier')
        home = carrier.get_transforms()[0,1]
        initial = panel.get_transforms()[:,:3].copy()
        names = robot.shared_metatype.dof_names
        fingers = [i for i,n in enumerate(names) if n.endswith(('_1_joint','_2_joint'))]
        assert len(fingers)==20
        targets=np.zeros((1,len(names)),np.float32)
        targets[0,fingers]=.4
        robot.set_dof_position_targets(targets,np.array([0],dtype=np.uint32))
        for i in range(1,1001):
            step(i)
        err = np.max(np.abs(robot.get_dof_positions()[0,fingers]-.4))
        motion = np.linalg.norm(panel.get_transforms()[:,:3]-initial,axis=1).max()
        travel = carrier.get_transforms()[0,1]-home
        assert abs(travel-.35)<.01,travel
        assert err < .16 and motion < .05,(err,motion)
        print(f'PASS Isaac PhysX: 39 DOFs, 20 finger drives, max error {err:.3f} rad, panel displacement {motion:.4f} m',flush=True)
    finally:
        sim.detach_stage()
        cache.Erase(sid)


if __name__=='__main__':
    from isaacsim import SimulationApp
    app=SimulationApp({'headless':True})
    try:
        validate()
    finally:
        app.close()
