"""TI01 demonstration video: seed 1000's slope walked up then down at 6x, one file. Run under the render lock:
flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s15_terrain-interaction/TI01_video.py  (MUJOCO_GL=glfw, DISPLAY set)."""
import pathlib
import subprocess
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ti_common as ti  # noqa: E402

SEED, SPEED = 1000, 6.0
S5 = ti.stage('s05_terrain')
import fix_5_03 as FX3  # noqa: E402

a = round(float(np.random.default_rng(SEED).uniform(10.0, 18.0)), 1)
mp4 = HERE / 'media' / 'TI01_incline.mp4'
mp4.parent.mkdir(exist_ok=True)
up_scene, dn_scene = S5.G.ramp_scene(a), S5.G.ramp_scene(a, down=True)
kw = dict(speed=SPEED, t_skip=S5.SPAWN_S, distance=1.7, azimuth=100, elevation=-12)
parts = [mp4.with_name('_TI01_up.mp4'), mp4.with_name('_TI01_down.mp4')]   # the two scenes are different models: one recorder each
rec = S5.G.Lapse(S5.G.model_for(up_scene), parts[0], **kw)
up, _, _, pose = S5.walk(up_scene, 0.9, rec=rec, **{**S5.GAIT_502, 'T': tuple(S5.GAIT_502['T'])})
S5.G.finish(rec, pose.d, mp4.with_suffix('.png'), HERE, {})
gait = {k: tuple(v) if isinstance(v, list) else v for k, v in FX3.PARAMS.items()}
rec = S5.G.Lapse(S5.G.model_for(dn_scene), parts[1], **kw)
with FX3.reanchored():
    dn, *_ = S5.walk(dn_scene, 0.9, rec=rec, **gait)
S5.G.finish(rec, None, None, HERE, {})
lst = mp4.with_name('_TI01_list.txt'); lst.write_text(''.join(f"file '{q}'\n" for q in parts))
subprocess.run(['ffmpeg', '-v', 'error', '-y', '-f', 'concat', '-safe', '0', '-i', str(lst), '-c', 'copy', str(mp4)], check=True)
for q in (*parts, lst):
    q.unlink()
print(f'angle {a} deg: up {up["outcome"]} {up["duration_s"]:.1f} s, down {dn["outcome"]} {dn["duration_s"]:.1f} s', flush=True)
