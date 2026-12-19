"""Open the NIST apparatus in the MuJoCo viewer with the task logic running.

    pip install mujoco
    python view.py

Double-click a part, then Ctrl + right-drag to push it (buttons, door lever, drawers, bulbs, tote). The task state
(buttons on, door latched, bulbs in, can crushed, tote crossings) is printed when it changes.
"""
import os
import time

import mujoco
import mujoco.viewer

from tasks import Tasks

HERE = os.path.dirname(os.path.abspath(__file__))
m = mujoco.MjModel.from_xml_path(os.path.join(HERE, 'nist_apparatus.xml'))
d = mujoco.MjData(m)
mujoco.mj_resetDataKeyframe(m, d, 0)
tasks = Tasks(m)
last = None
with mujoco.viewer.launch_passive(m, d) as v:
    while v.is_running():
        t0 = time.time()
        mujoco.mj_step(m, d)
        state = tasks.update(d)
        if state != last:
            print(state)
            last = state
        v.sync()
        time.sleep(max(0.0, m.opt.timestep - (time.time() - t0)))
