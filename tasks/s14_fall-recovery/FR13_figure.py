"""FR13 figure and video (helper named for FR13)."""
import pathlib
import subprocess
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import scenes  # noqa: E402,F401  (puts skills/ and modules/ on sys.path)
import sim  # noqa: E402
import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

COL = dict(prone=fs.C['plan'], left=fs.C['est'], right=fs.C['est2'], inverted=fs.C['good'])
LABEL = dict(prone='belly down', left='left side', right='right side', inverted='on the back')


def _cls(r):
    return r['posture']


def figure(res, path):
    """(a) angle between the body z axis and the slope normal against time, one line per start, coloured by the starting posture;
    (b) largest in-plane distance of the base from its rest position (limit 0.5 m); (c) recovery time."""
    fig, ax = plt.subplots(1, 3, figsize=(12.5, 3.7), gridspec_kw=dict(width_ratios=[1.35, 1, 1]))
    for r in res:
        A = np.array(r['trace'])
        t, tilt = A[:, 0] - r['t0'], A[:, 2]
        ax[0].plot(t, tilt, color=COL[_cls(r)], lw=0.8, alpha=0.8)
        ax[0].plot(t[-1], tilt[-1], 'o' if r['success'] else 'x', color=COL[_cls(r)] if r['success'] else fs.C['bad'], ms=3.5)
    for c in COL:
        ax[0].plot([], [], color=COL[c], label=f"{LABEL[c]} ({sum(_cls(r) == c for r in res)})")
    ax[0].axhline(5, color=fs.C['bad'], lw=0.7, ls='--')
    ax[0].set(xlabel='time (s)', ylabel='body z to slope normal (deg)', ylim=(-3, 185), xlim=(0, None),
              title=f'{len(res)} starts on 10 deg: tilt to the slope (dashed: 5 deg)')
    ax[0].legend(loc='upper right', fontsize=7, ncol=2)
    for i, r in enumerate(res):
        ax[1].bar(i, r['max_slide_m'], color=COL[_cls(r)], width=0.75)
    ax[1].axhline(0.5, color=fs.C['bad'], lw=0.9, ls='--')
    ax[1].set(xticks=range(len(res)), xticklabels=[str(r['seed'] % 1000) for r in res], xlabel='seed (mod 1000)', ylabel='max base slide (m)',
              title='slide of the base (dashed: 0.5 m)')
    for i, r in enumerate(res):
        ok = r['success']
        ax[2].bar(i, r['recovery_s'] if ok else 0, color=COL[_cls(r)], width=0.75)
        if not ok:
            ax[2].text(i, 0.5, 'x', ha='center', color=fs.C['bad'])
    ax[2].set(xticks=range(len(res)), xticklabels=[str(r['seed'] % 1000) for r in res], xlabel='seed (mod 1000)', ylabel='recovery time (s)',
              title='time to the standing predicate')
    fs.save(fig, path)


def video(res, entry, mp4, max_s=19.8):
    """Two starts one after the other (the back and a side), each from the first frame to half a second after it stands, on the
    tilted floor. A bar names the time, the FR05 label and the phase."""
    from types import SimpleNamespace
    from PIL import Image, ImageDraw
    import FR13_slope as W
    pick = []
    for want in ('inverted', 'left', 'prone'):
        c = [r for r in res if r['success'] and r['posture'] == want]
        if c:
            pick.append(min(c, key=lambda r: r['recovery_s']))
    total, chosen, parts = 0.0, [], []
    for r in pick:
        if total + r['recovery_s'] + 1.0 <= max_s:
            chosen.append(r); total += r['recovery_s'] + 1.0
    for r in chosen:
        part = pathlib.Path(mp4).with_suffix(f'.{r["seed"]}.part.mp4')

        class Banner(sim.Recorder):
            runner = None
            t_off = None

            def __call__(self, m, d):
                if Banner.t_off is None:
                    Banner.t_off = d.time - 0.3
                self.real = d
                return super().__call__(m, SimpleNamespace(time=d.time - Banner.t_off))

            def render(self, d):
                img = super().render(self.real)
                if img is None or Banner.runner is None:
                    return img
                rn = Banner.runner
                ph = rn.phases[-1][1] if rn.phases else ''
                im = Image.fromarray(img); dr = ImageDraw.Draw(im); dr.rectangle([0, 0, im.width, 34], fill=(60, 70, 90))
                dr.text((10, 9), f'slope 10 deg   t = {rn.now():5.2f} s   FR05 label: {rn.clf.label or "-":9s} phase: {ph}', fill=(255, 255, 255))
                return np.asarray(im)
        m0, _, _ = W.fallen_slope(r['seed'], r['posture'], entry.get('conditions'))
        rec = Banner(m0, part, width=960, height=540, fps=30, distance=1.7, azimuth=150.0, elevation=-18.0, contacts=True)

        def hook(rn):
            Banner.runner = rn
        W.trial(r['seed'], entry.get('conditions'), rec=rec, rec_hook=hook)
        rec.close(); rec.__exit__()
        parts.append(part)
    lst = pathlib.Path(mp4).with_suffix('.txt')
    lst.write_text(''.join(f"file '{p}'\n" for p in parts))
    pathlib.Path(mp4).parent.mkdir(exist_ok=True, parents=True)
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0', '-i', str(lst), '-c', 'copy', str(mp4)], check=True)
    for p in parts + [lst]:
        p.unlink()
    return [r['seed'] for r in chosen]
