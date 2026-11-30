"""FR12 demonstration video and frame strip for one seed (the obstructed run with a banner: attempt, tilt change, stop).
usage: FR12_video.py <seed> <tag>   Run under flock /tmp/go2_render.lock."""
import json, pathlib, sys
import numpy as np
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import task_FR12 as T
from task_FR12 import start, one, sim, quat_to_R


def video(seed, conditions, mp4, frames_png):
    """The obstructed run of `seed` with a banner (attempt, tilt change, stop). Also a 5-frame strip as frames_png."""
    from PIL import Image, ImageDraw
    snap_t = (0.0, 1.0, 3.2, 5.4, 7.0)
    box = dict(frames=[], t0=None)
    m, d, cond = start(seed, conditions, True)
    R = quat_to_R(d.qpos[3:7]); u = -R[:, 2][:2]
    az = float(np.degrees(np.arctan2(u[1], u[0])) + 90.0)

    class Banner(sim.Recorder):
        def __init__(self, m, st, **kw):
            super().__init__(m, mp4, **kw); self.st = st

        def render(self, d):
            img = super().render(d)
            if img is None:
                return img
            t = d.time - box['t0']
            c = self.st['curve'][-1][1] if self.st['curve'] else 0.0
            name = ('STOPPED: obstructed, damped hold' if self.st['obstructed'] else
                    ('attempt 1' if len(self.st['starts']) < 2 else 'retry'))
            im = Image.fromarray(img); dr = ImageDraw.Draw(im); dr.rectangle([0, 0, im.width, 34], fill=(60, 70, 90))
            dr.text((10, 9), f't = {t:4.2f} s   {name}   tilt change {c:5.1f} deg', fill=(255, 255, 255))
            return np.asarray(im)

        def __call__(self, m, d):
            if box['t0'] is None:
                box['t0'] = d.time
            t = d.time - box['t0']
            if len(box['frames']) < len(snap_t) and t + 1e-9 >= snap_t[len(box['frames'])]:
                box['frames'].append(self.render(d))
            return super().__call__(m, d)
    holder = {}

    def factory(m, st):
        holder['rec'] = Banner(m, st, width=960, height=540, fps=30, distance=1.9, azimuth=az, elevation=-22.0)
        return holder['rec']
    r = one(seed, conditions, True, rec_factory=factory)
    holder['rec'].close(); holder['rec'].__exit__()
    if len(box['frames']) == len(snap_t):
        strip = np.concatenate([np.asarray(Image.fromarray(f).resize((384, 216))) for f in box['frames']], axis=1)
        Image.fromarray(strip).save(frames_png, optimize=True)
    return r



if __name__ == '__main__':
    seed, tag = int(sys.argv[1]), sys.argv[2]
    cond = json.loads((HERE / 'acceptance.json').read_text())['FR12']['conditions']
    r = video(seed, cond, HERE / 'media' / f'{tag}.mp4', HERE / 'figures' / f'{tag}_frames.png')
    print(r['status'], r['reason'], r['metrics']['stop_t'])
