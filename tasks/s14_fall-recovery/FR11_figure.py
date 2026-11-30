"""FR11 figure and video (helper named for FR11)."""
import pathlib
import subprocess
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import scenes as S  # noqa: E402
import sim  # noqa: E402
import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

COL = dict(prone=fs.C['plan'], left=fs.C['est'], right=fs.C['est2'], inverted=fs.C['good'])
LABEL = dict(prone='belly down', left='left side', right='right side', inverted='on the back')


def figure(res, path):
    """(a) true trunk tilt against time, one line per start, coloured by the resting class; the end of a successful run is a dot,
    a failure a cross. (b) recovery time of the successful starts by class. (c) recovery time against the tilt of the start."""
    fig, ax = plt.subplots(1, 3, figsize=(12.5, 3.7), gridspec_kw=dict(width_ratios=[1.35, 1, 1]))
    for r in res:
        A = np.array(r['trace'])
        if not len(A):
            continue
        t, tilt = A[:, 0] - r['t0'], A[:, 2]
        ax[0].plot(t, tilt, color=COL[r['start']], lw=0.7, alpha=0.7)
        ax[0].plot(t[-1], tilt[-1], 'o' if r['success'] else 'x', color=COL[r['start']] if r['success'] else fs.C['bad'], ms=3.5)
    for c in COL:
        ax[0].plot([], [], color=COL[c], label=f"{LABEL[c]} ({sum(r['start'] == c for r in res)})")
    ax[0].axhline(5, color=fs.C['bad'], lw=0.7, ls='--')
    ax[0].set(xlabel='time (s)', ylabel='trunk tilt from upright (deg)', ylim=(-3, 185), xlim=(0, None),
              title=f'{len(res)} random starts: tilt (dashed: 5 deg)')
    ax[0].legend(loc='upper right', fontsize=7, ncol=2)
    for i, c in enumerate(COL):
        v = [r['recovery_s'] for r in res if r['start'] == c and r['success']]
        if v:
            ax[1].scatter(i + np.linspace(-0.2, 0.2, len(v)) if len(v) > 1 else [i], v, s=11, color=COL[c], alpha=0.8)
            ax[1].plot([i - 0.3, i + 0.3], [np.median(v)] * 2, color=fs.C['ink'], lw=1)
        nf = sum(1 for r in res if r['start'] == c and not r['success'])
        if nf:
            ax[1].text(i, 19.2, f'{nf} failed', ha='center', fontsize=7, color=fs.C['bad'])
    ax[1].axhline(20, color=fs.C['bad'], lw=0.8, ls='--')
    ax[1].set(xticks=range(4), xticklabels=[LABEL[c].replace(' ', '\n') for c in COL], ylabel='recovery time (s)', ylim=(0, 21),
              title='recovery time by class (bar: median)')
    for r in res:
        ok = r['success']
        ax[2].plot(r['start_tilt_deg'], r['recovery_s'] if ok else 20.5, 'o' if ok else 'x', ms=4, mew=1.2,
                   color=COL[r['start']] if ok else fs.C['bad'])
    for x in (45, 135):
        ax[2].axvline(x, color=fs.C['gt'], lw=0.7, ls=':')
    ax[2].set(xlabel='tilt of the resting start (deg)', ylabel='recovery time (s)', ylim=(0, 21.5), xlim=(0, 185),
              title='start tilt (dotted: class boundaries)')
    fs.save(fig, path)


def video(res, entry, mp4, max_s=19.8):
    """Three starts one after the other, each from the first frame to half a second after it stands: the back start, a side
    start and a belly-down start. A bar names the time, the FR05 label and the phase."""
    from types import SimpleNamespace
    from PIL import Image, ImageDraw
    import FR11_recover as R
    pick = []
    for want in ('inverted', 'side', 'prone'):
        c = [r for r in res if r['success'] and (r['start'] in ('left', 'right') if want == 'side' else r['start'] == want)]
        if c:
            pick.append(min(c, key=lambda r: r['recovery_s']))
    total = 0.0
    chosen = []
    for r in pick:
        if total + r['recovery_s'] + 1.0 <= max_s:
            chosen.append(r); total += r['recovery_s'] + 1.0
    parts = []
    for r in chosen:
        part = pathlib.Path(mp4).with_suffix(f'.{r["seed"]}.part.mp4')

        class Banner(sim.Recorder):
            runner = None
            t_off = None

            def __call__(self, m, d):             # the recorder clocks frames from d.time = 0; this run starts after the drop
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
                dr.text((10, 9), f't = {rn.now():5.2f} s   FR05 label: {rn.clf.label or "-":9s} phase: {ph}', fill=(255, 255, 255))
                return np.asarray(im)
        m0, _, _ = S.scene(r['seed'], entry.get('conditions'))
        rec = Banner(m0, part, width=960, height=540, fps=30, distance=1.7, azimuth=150.0, elevation=-18.0, contacts=True)

        def hook(rn):
            Banner.runner = rn
        t = R.trial(r['seed'], entry.get('conditions'), rec=rec, rec_hook=hook)
        rec.close(); rec.__exit__()
        parts.append(part)
    lst = pathlib.Path(mp4).with_suffix('.txt')
    lst.write_text(''.join(f"file '{p}'\n" for p in parts))
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0', '-i', str(lst), '-c', 'copy', str(mp4)], check=True)
    for p in parts + [lst]:
        p.unlink()
    return [r['seed'] for r in chosen]
