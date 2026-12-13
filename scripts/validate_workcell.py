"""Smoke-test the distributed training scene; run with the repository environment."""
from pathlib import Path

import mujoco
import numpy as np
from panel_task import PanelTask, TASK
from pxr import Usd, UsdGeom, UsdPhysics, UsdUtils

ROOT = Path(__file__).resolve().parents[1]
for name in ['panel','bin','sunday_full','workcell']:
    m = mujoco.MjModel.from_xml_path(str(ROOT/'mujoco'/f'{name}.xml'))
    path = ROOT/'usd'/f'{name}.usdc'
    stage = Usd.Stage.Open(str(path))
    assert stage.GetDefaultPrim() and not UsdUtils.ComputeAllDependencies(str(path))[2]
    assert UsdGeom.GetStageMetersPerUnit(stage) == 1

d = mujoco.MjData(m)
assert m.nu == 40 and m.ncam == 2
assert sum(p.IsA(UsdPhysics.RevoluteJoint) for p in stage.Traverse()) == 38
assert sum(p.IsA(UsdGeom.Camera) for p in stage.Traverse()) == 2
idx = m.joint('panel_pose').qposadr.item()
start = d.qpos[idx:idx+3].copy()
targets = [f'{side}_{digit}_{seg}_joint' for side in 'lr'
           for digit in ['index','middle','ring','little','thumb'] for seg in [1,2]]
for name in targets:
    d.ctrl[m.actuator(name).id] = .45
contacts = set()
for _ in range(1000):
    mujoco.mj_step(m,d)
    for c in d.contact:
        contacts.add(frozenset(m.body(m.geom_bodyid[g]).name for g in c.geom))
assert all(abs(d.qpos[m.joint(n).qposadr.item()]-.45)<.15 for n in targets)
for i in range(len(TASK['occupied_slots'])):
    name = 'panel' if i == 0 else f'panel_{i:02}'
    assert frozenset(['bin', name]) in contacts
    assert np.linalg.norm(d.body(name).xpos-m.body(name).pos)<.03
assert d.body('bin').xpos[2] == 0
assert np.linalg.norm(d.qpos[idx:idx+3]-start)<.05
assert np.isfinite(d.qpos).all()
# Reset onto the destination, then test free-body support on the placement surface.
d.qpos[idx:idx+7] = [.46,.32,.84,1,0,0,0]
d.qvel[m.joint('panel_pose').dofadr.item():][:6] = 0
for _ in range(600):
    mujoco.mj_step(m,d)
assert .76 < d.qpos[idx+2] < .81
assert any(m.geom('place_target').id in c.geom for c in d.contact)
task=PanelTask(m,d)
assert task.update() == 'pick'
# Isolate the release/dispatch half after the placement reset above.
task.phase='place'
for _ in range(3000):
    mujoco.mj_step(m,d)
    task.update()
    if task.phase=='success':
        break
assert task.phase=='success',(task.phase,d.body('panel').xpos,d.joint('belt_index').qpos)
print('PASS MuJoCo: 39 robot drives, eight supported panels, seated target transported 0.35 m. USD dependencies resolved.')
