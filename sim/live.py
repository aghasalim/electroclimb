"""Watch the robot climb live in the MuJoCo viewer (flat-pad rule, soft ankle).

    ../.venv/bin/mjpython live.py            # wall
    ../.venv/bin/mjpython live.py ceiling    # under a ceiling
    ../.venv/bin/mjpython live.py trot       # two-pad trot under a ceiling

On macOS the viewer needs mjpython (it comes with the mujoco package).
"""
import sys
import time

import mujoco.viewer

from flat import FlatGait, TrotGait, walk

MODES = {
    "wall":    (90,  FlatGait, [(None, 0, 0, 8)]),
    "ceiling": (180, FlatGait, [(None, 0, 0, 8)]),
    "trot":    (180, TrotGait, [(None, 0, 0, 12)]),
}

viewer = None
t0 = None


def on_step(env, n):
    global viewer, t0
    if viewer is None:
        viewer = mujoco.viewer.launch_passive(env.model, env.data)
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING   # follow the body
        viewer.cam.trackbodyid = env.torso
        viewer.cam.distance, viewer.cam.elevation = 0.9, -35
        t0 = time.time()
    if n % 10:                      # draw every 10 physics steps
        return
    if not viewer.is_running():
        raise SystemExit
    viewer.sync()
    lag = env.data.time - (time.time() - t0)   # run at real time
    if lag > 0:
        time.sleep(lag)


if __name__ == "__main__":
    mode = sys.argv[1] if len(sys.argv) > 1 else "wall"
    tilt, gait, plan = MODES[mode]
    (pose,), failed, grips, torque, secs = walk(tilt, plan, gait, on_step=on_step)
    print(f"{mode}: {pose[0] * 100:.1f} cm in {secs:.0f} s, failed={failed}, "
          f"pads gripping {grips:.1f} on average, peak torque {torque:.2f} N*m")
    while viewer is not None and viewer.is_running():   # keep the window open
        viewer.sync()
        time.sleep(0.05)
