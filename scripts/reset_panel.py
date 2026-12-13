"""Reset a MuJoCo workcell panel in one slot, indexed from the robot end."""
import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
LAYOUT = json.loads((ROOT/'assets/bin/layout.json').read_text())


def reset_panel(model, data, row, column):
    ny,nx = LAYOUT['rows'],LAYOUT['columns']
    if not (0 <= row < ny and 0 <= column < nx):
        raise ValueError(f'Expected row 0..{ny-1}, column 0..{nx-1}')
    mujoco.mj_forward(model,data)
    body = data.body('bin')
    rotation = body.xmat.reshape(3,3)
    local = np.array([(column-(nx-1)/2)*LAYOUT['pitch_x'],
                      (row-(ny-1)/2)*LAYOUT['pitch_y'],LAYOUT['bottom']+.068])
    joint=model.joint('panel_pose')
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
    args=parser.parse_args()
    model=mujoco.MjModel.from_xml_path(str(ROOT/'mujoco/workcell.xml'))
    data=mujoco.MjData(model)
    reset_panel(model,data,args.row,args.column)
    mujoco.mj_step(model,data,nstep=500)
    print('panel xyz in metres:',data.body('panel').xpos)
