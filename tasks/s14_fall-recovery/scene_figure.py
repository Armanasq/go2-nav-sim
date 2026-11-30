"""Figure of the stage 14 scenes: four fallen postures, a 10 deg slope with an inverted robot, and the blocker next to a side
lying robot. usage: DISPLAY=:1 MUJOCO_GL=glfw flock /tmp/go2_render.lock python scene_figure.py"""
import pathlib

import numpy as np
import matplotlib.pyplot as plt

import scenes as S
import sim
import figstyle as fs  # noqa: F401  (sets the repository plot style)

HERE = pathlib.Path(__file__).resolve().parent


def still(m, d, az=135.0):
    rec = sim.Recorder(m, None, width=480, height=320, distance=1.0, azimuth=az, elevation=-20)
    img = rec.render(d) if hasattr(rec, 'render') else None
    rec.__exit__()
    return img


def main():
    cases = []
    for p in ('prone', 'left', 'right', 'inverted'):
        m, d, c = S.fallen(1000, p); cases.append((f'{p} (z {d.qpos[2]:.3f} m)', m, d))
    m, d, c = S.scene(1000); S.tilt_floor(m, d, 10, 0)
    S.drop(m, d, S.axis_angle_R([1, 0, 0], np.pi), S.Q_LIE, 0.0, xy=(0, 0), settle_s=3.0); cases.append(('inverted on a 10 deg slope', m, d))
    m, d, c = S.fallen(1000, 'left', blocker=True)
    y = d.qpos[1] + 0.35; S.place_blocker(m, d, d.qpos[0], y); cases.append(('side lying, box 0.35 m away', m, d))
    fig, ax = plt.subplots(2, 3, figsize=(10.5, 5.2))
    for a, (t, m, d) in zip(ax.ravel(), cases):
        a.imshow(still(m, d)); a.set_title(t, fontsize=9); a.axis('off')
    fig.tight_layout(); fs.save(fig, HERE / 'figures' / 'scenes'); plt.close(fig)


if __name__ == '__main__':
    main()
