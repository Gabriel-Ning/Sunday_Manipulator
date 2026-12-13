"""Reset a MuJoCo workcell panel in one slot, indexed from the robot end."""
import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
LAYOUT = json.loads((ROOT/'assets/bin/layout.json').read_text())


def reset_panel(model, data, row, column, panel="panel"):
    ny,nx = LAYOUT['rows'],LAYOUT['columns']
    if not (0 <= row < ny and 0 <= column < nx):
        raise ValueError(f'Expected row 0..{ny-1}, column 0..{nx-1}')
    mujoco.mj_forward(model,data)
    body = data.body('bin')
    rotation = body.xmat.reshape(3,3)
    local = np.array([(column-(nx-1)/2)*LAYOUT['pitch_x'],
                      (row-(ny-1)/2)*LAYOUT['pitch_y'],LAYOUT['bottom']+.068])
    destination=body.xpos+rotation@local
    for other in range(model.njnt):
        if model.jnt_type[other] != mujoco.mjtJoint.mjJNT_FREE:
            continue
        other_name=model.body(model.jnt_bodyid[other]).name
        if other_name!=panel and np.linalg.norm(data.body(other_name).xpos-destination)<.05:
            raise ValueError(f'Slot ({row}, {column}) occupied by {other_name}')
    joint=model.joint(panel+'_pose')
    i=joint.qposadr.item()
    data.qpos[i:i+3]=body.xpos+rotation@local
    orientation=np.zeros(4)
    mujoco.mju_mulQuat(orientation,body.xquat,np.array([2**-.5,2**-.5,0,0]))
    data.qpos[i+3:i+7]=orientation
    j=joint.dofadr.item()
    data.qvel[j:j+6]=0
    data.qacc_warmstart[j:j+6]=0
    mujoco.mj_forward(model,data)


if __name__ == '__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--row',type=int,default=0)
    parser.add_argument('--column',type=int,default=0)
    parser.add_argument('--panel',default='panel')
    args=parser.parse_args()
    model=mujoco.MjModel.from_xml_path(str(ROOT/'mujoco/workcell.xml'))
    data=mujoco.MjData(model)
    reset_panel(model,data,args.row,args.column,args.panel)
    mujoco.mj_step(model,data,nstep=500)
    print('panel xyz in metres:',data.body(args.panel).xpos)
