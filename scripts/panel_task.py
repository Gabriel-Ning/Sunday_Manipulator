"""One policy episode handles one selected free panel among independently simulated neighbours."""
import json
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
TASK = json.loads((ROOT/'assets/bin/task.json').read_text())
LAYOUT = json.loads((ROOT/'assets/bin/layout.json').read_text())
HALF_EXTENTS = np.array([.12149, .06488, .02884])


class PanelTask:
    def __init__(self, model, data, panel='panel'):
        self.model = model
        self.data = data
        names = ['panel' if i == 0 else f'panel_{i:02}' for i in range(len(TASK['occupied_slots']))]
        if panel not in names:
            raise ValueError(f'Choose a panel from {names}')
        self.target = model.body(panel).id
        self.carrier = model.body('carrier').id
        self.hand = {model.body(i).id for i in range(model.nbody) if
                     model.body(i).name.endswith(('_palm','_1','_2')) and
                     model.body(i).name.startswith(('r_', 'l_'))}
        self.belt = model.actuator('belt_index').id
        self.phase = 'pick'
        self.stable_time = 0.
        self.last_time = data.time
        data.ctrl[self.belt] = 0

    def update(self):
        """Call after physics steps. Robot controls belong to the policy."""
        m, d = self.model, self.data
        dt = d.time - self.last_time
        self.last_time = d.time
        touching = set()
        for contact in d.contact:
            a,b = m.geom_bodyid[contact.geom]
            if a == self.target:
                touching.add(b)
            elif b == self.target:
                touching.add(a)
        held = bool(touching & self.hand)
        panel = d.body(self.target)
        rotation = panel.xmat.reshape(3,3)
        bottom = panel.xpos[2] - abs(rotation[2]) @ HALF_EXTENTS
        if self.phase == 'pick' and held and bottom > d.body('bin').xpos[2]+LAYOUT['outer_height']:
            self.phase = 'place'
        offset = panel.xpos - d.site('place_pose').xpos
        seated = (self.carrier in touching and not held and rotation[2,2] > .97 and
                  rotation[0,0] > .97 and np.all(np.abs(offset) < [.013,.014,.016]))
        if self.phase == 'place':
            self.stable_time = self.stable_time + dt if seated else 0
            if self.stable_time >= .25:
                self.phase = 'dispatch'
        if self.phase == 'dispatch':
            d.ctrl[self.belt] = min(TASK['carrier_travel_m'], d.ctrl[self.belt] + .12 * dt)
            if d.joint('belt_index').qpos[0] > TASK['carrier_travel_m']-.005 and seated:
                self.phase = 'success'
        return self.phase


if __name__ == '__main__':
    import argparse
    import time
    import mujoco.viewer

    parser = argparse.ArgumentParser()
    parser.add_argument('--panel', default='panel')
    selected = parser.parse_args().panel
    model = mujoco.MjModel.from_xml_path(str(ROOT/'mujoco/workcell.xml'))
    data = mujoco.MjData(model)
    task = PanelTask(model,data,selected)
    with mujoco.viewer.launch_passive(model,data) as viewer:
        print(f'{selected}: pick',flush=True)
        while viewer.is_running():
            start = time.monotonic()
            if data.time < task.last_time:
                task = PanelTask(model,data,selected)
            previous = task.phase
            mujoco.mj_step(model,data)
            if task.update() != previous:
                print(f'{selected}: {task.phase}',flush=True)
            viewer.sync()
            time.sleep(max(0, model.opt.timestep-(time.monotonic()-start)))
