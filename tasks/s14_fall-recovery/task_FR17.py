"""FR17 Resume an interrupted navigation mission.

The module 15 box mission (start (0, 0), goal (4, 0), box at (2.0, 0.3)) in MuJoCo with the module 11 InEKF and the module 15 Navigator.
A side shove 8 s into the walk topples the robot; the chain FR06 (interrupt), FR05 (posture), FR07/FR08/FR09/FR10 (recovery), FR15 (stand, new
filter), FR16 (reassessment: gravity, gyro yaw, scan-to-map match) hands the Navigator a pose it can re-plan from. The supervisor and the
scoring are in FR17_chain.py (read it first; it is the body of this task), the scan matcher in FR17_reassess.py, the model in FR17_world.py.
Three runs per seed, same seed and same model: `base` (no shove, the path reference), `fix` (the chain) and `naive` (the chain without FR16:
FR15 restarts the filter at the dead-reckoned pose of the instant of the fall, level, with the gyro-integrated yaw, and nothing corrects it).
run(args) is called by run.py (motionlab.stage_main); `python task_FR17.py --split tuning [--video]` runs it alone."""
import argparse
import json
import multiprocessing as mp
import pathlib
import sys
import time

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import FR17_chain as C  # noqa: E402
import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import sim  # noqa: E402
import scenes as S  # noqa: E402

MEASURED = {
    "mission_completion_rate": "fraction of seeds whose true base ended within 0.30 m of the goal, standing, before 70 s of mission",
    "final_goal_error_m": "true distance to the goal at the end, m; maximum over seeds (inf for a seed that did not finish)",
    "n_collisions": "contacts between the robot body and the box during the mission (feet and shins excluded), summed over seeds",
    "resume_delay_max_s": "time from the true tilt passing 45 deg to the first navigator command accepted again, s; maximum",
    "path_length_ratio_max": "driven path with the fall / path of the same seed without it; maximum. The driven path is the base path while the Navigator commands the walk (before the fall and after the resume); the fall and the recovery are not navigation",
    "all_interrupted": "the shove made the robot fall (true tilt over 45 deg) in every seed",
    "naive_goal_error_m_min": "goal error of the run without FR16 (filter restarted at the pose of the fall), minimum over seeds, m",
    "path_total_ratio_max": "reported, not judged: the whole base path with the fall and the recovery / path without it, maximum",
    "fall_excursion_max_m": "reported, not judged: base path length from the first command lost to the first command regained, maximum",
    "est_goal_error_max_m": "reported, not judged: the estimate's distance to the goal at the end, maximum (the Navigator's tolerance is 0.15 m)",
    "fix_pose_error_max_m": "reported, not judged: position error of the FR16 pose fix, maximum",
    "fix_yaw_error_max_deg": "reported, not judged: yaw error of the FR16 pose fix, maximum",
    "prior_pose_error_min_m": "reported, not judged: position error of the dead-reckoned pose at the fix (what the naive run restarts from), minimum",
    "running_goal_error_m_min": "reported, not judged: goal error of the control whose filter keeps running through the fall and is never restarted, minimum over seeds, m",
    "naive_collisions": "reported, not judged: box contacts of the naive runs, summed",
}
def seed_row(b, f, n):
    done = bool(f['stage'] == 'start' and f['arrived'] and f['final_err'] <= 0.30 and not f['fell_at_end'])
    ra = f.get('reassess') or {}
    return dict(seed=int(f['seed']), completed=done, final_goal_error_m=float(f['final_err']), est_goal_error_m=float(f['est_goal_err']),
                n_collisions=int(f['n_collisions']), resume_delay_s=f.get('resume_delay_s'), interrupted=bool(f['shove_interrupted']), stage=f['stage'],
                path_ratio=float(f['driven_len'] / b['path_len']), path_total_ratio=float(f['path_len'] / b['path_len']),
                fall_excursion_m=float(f['path_len'] - f['driven_len']), base_path_m=float(b['path_len']), base_goal_error_m=float(b['final_err']),
                naive_goal_error_m=float(n['final_err']), naive_collisions=int(n['n_collisions']), naive_stage=n['stage'],
                shove_N=float(f['shove_N']), shove_dir=list(f['shove_dir']), attempts=f.get('attempts'), t_detect=f.get('t_detect'),
                t_stood=f.get('t_stood'), prior_err_m=ra.get('prior_err', [None])[0], fix_err_m=ra.get('fix_err', [None])[0],
                fix_yaw_err_deg=None if not ra else abs(ra['fix_err'][1]), friction_scale=f['cond']['friction_scale'], payload_kg=f['cond']['payload_kg'])


def figure(rows, runs, path):
    """Top-down paths of every seed (thin), the first seed in detail, and the distance to the goal against time for it."""
    fig, ax = plt.subplots(1, 2, figsize=(11.5, 3.9), gridspec_kw=dict(width_ratios=[1.35, 1]))
    bx = S.NAV['world'].boxes[0]; goal = np.array(S.NAV['goal'])
    a = ax[0]
    a.add_patch(plt.Rectangle((bx[0] - bx[2] / 2, bx[1] - bx[3] / 2), bx[2], bx[3], color=fs.C['gt'], alpha=0.5, lw=0))
    a.plot(*goal, marker='*', ms=11, color=fs.C['good'], ls='', label='goal')
    for i, (b, f, n) in enumerate(runs):
        tr = f['trace']
        a.plot(tr[:, 1], tr[:, 2], color=fs.C['est'] if i else fs.C['gt'], lw=0.6 if i else 1.4, alpha=0.5 if i else 1.0, label='truth, other seeds' if i == 1 else None)
        if i == 0:
            a.plot([], [], color=fs.C['gt'], lw=1.4, label='truth, first seed, chain with FR16')
            tn = n['trace']; a.plot(tn[:, 1], tn[:, 2], color=fs.C['bad'], lw=1.0, ls='--', label='truth, run without FR16')
            e = f['est']; a.plot(e[:, 1], e[:, 2], color=fs.C['plan'], lw=0.9, ls=':', label='estimate, fix run')
            a.plot(*tr[np.argmax(tr[:, 3] > 45.0), 1:3], marker='x', color=fs.C['bad'], ms=8, ls='', label='tilt 45 deg (shove)')
    a.set(xlabel='x (m)', ylabel='y (m)', title=f'box mission, {len(runs)} seeds; first seed in detail', aspect='equal', xlim=(-0.2, 4.4), ylim=(-2.1, 1.0))
    a.legend(fontsize=6.5, loc='upper left', ncol=2)
    f0, n0, b0 = runs[0][1], runs[0][2], runs[0][0]
    a = ax[1]
    for r, col, lab in ((b0, fs.C['good'], 'no shove'), (f0, fs.C['gt'], 'shove, chain with FR16'), (n0, fs.C['bad'], 'shove, chain without FR16')):
        tr = r['trace']; a.plot(tr[:, 0] - r['t_trot'], np.hypot(tr[:, 1] - goal[0], tr[:, 2] - goal[1]), color=col, label=lab, lw=1.1)
    a.axhline(0.30, color=fs.C['bad'], ls=':', lw=0.8); a.text(0.3, 0.33, 'accept 0.30 m', fontsize=7, color=fs.C['bad'])
    a.axvline(f0['t_detect'], color=fs.C['plan'], ls=':', lw=1); a.axvline(f0['t_stood'], color=fs.C['plan'], ls=':', lw=1)
    a.text(f0['t_detect'] + 0.2, 3.3, 'fall', fontsize=7, color=fs.C['plan']); a.text(f0['t_stood'] + 0.2, 3.3, 'standing', fontsize=7, color=fs.C['plan'])
    a.set(xlabel='time since the trot start (s)', ylabel='true distance to the goal (m)', title='first seed', ylim=(0, 4.2)); a.legend(fontsize=7, loc='upper right')
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


class FastRecorder(sim.Recorder):
    """sim.Recorder that plays `speed` seconds of simulation per second of video."""
    speed = 1.5

    def __call__(self, m, d):
        if not (self.ok and self.mp4) or d.time + 1e-9 < self.n / self.fps * self.speed or self.n >= sim.MAX_SECONDS * self.fps:
            return None
        return self._emit(d)

    def _emit(self, d):
        if self.proc is None:
            import subprocess
            self.mp4.parent.mkdir(parents=True, exist_ok=True)
            self.proc = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{self.w}x{self.h}', '-r', str(self.fps), '-i', '-',
                                          '-c:v', 'libx264', '-preset', 'medium', '-crf', '24', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(self.mp4)], stdin=subprocess.PIPE)
        self.proc.stdin.write(self.render(d).tobytes()); self.n += 1


def video(seed, path):
    m0, _, _ = C.mission_model(seed)
    rec = FastRecorder(m0, path, width=960, height=540, fps=30, distance=3.4, azimuth=125, elevation=-32, contacts=False)
    o = C.run_mission_chain(seed, rec=rec)
    rec.close()
    return o


def run(args):
    entry = args.entry; seeds = entry[f'{args.split}_seeds']
    jobs = [(s, mode) for s in seeds for mode in ('base', 'fix', 'naive', 'running')]
    ctx = mp.get_context('fork')
    with ctx.Pool(min(len(jobs), 12)) as p:
        res = p.map(C.job, jobs, chunksize=1)
    by = {(o['seed'], o['mode']): o for o in res}
    runs = [(by[(s, 'base')], by[(s, 'fix')], by[(s, 'naive')]) for s in seeds]
    rows = [seed_row(*r) for r in runs]
    for r, s in zip(rows, seeds):
        r['running_goal_error_m'] = float(by[(s, 'running')]['final_err']); r['running_stage'] = by[(s, 'running')]['stage']
    inf = float('inf')
    delays = [r['resume_delay_s'] if r['resume_delay_s'] is not None else inf for r in rows]
    measured = dict(
        mission_completion_rate=float(np.mean([r['completed'] for r in rows])),
        final_goal_error_m=float(max(r['final_goal_error_m'] if r['stage'] == 'start' else inf for r in rows)),
        n_collisions=int(sum(r['n_collisions'] for r in rows)),
        resume_delay_max_s=float(max(delays)),
        path_length_ratio_max=float(max(r['path_ratio'] if r['stage'] == 'start' else inf for r in rows)),
        all_interrupted=bool(all(r['interrupted'] for r in rows)),
        naive_goal_error_m_min=float(min(r['naive_goal_error_m'] for r in rows)),
        path_total_ratio_max=float(max(r['path_total_ratio'] for r in rows)),
        fall_excursion_max_m=float(max(r['fall_excursion_m'] for r in rows)),
        est_goal_error_max_m=float(max(r['est_goal_error_m'] for r in rows)),
        fix_pose_error_max_m=float(max((r['fix_err_m'] if r['fix_err_m'] is not None else inf) for r in rows)),
        fix_yaw_error_max_deg=float(max((r['fix_yaw_err_deg'] if r['fix_yaw_err_deg'] is not None else inf) for r in rows)),
        prior_pose_error_min_m=float(min((r['prior_err_m'] if r['prior_err_m'] is not None else 0.0) for r in rows)),
        naive_collisions=int(sum(r['naive_collisions'] for r in rows)),
        running_goal_error_m_min=float(min(r['running_goal_error_m'] for r in rows)))
    name = f'{args.id}_resume_mission' + ('' if args.split == 'heldout' else '_tuning')
    outputs = []
    if all(r[1]['stage'] == 'start' for r in runs):
        figure(rows, runs, args.figures / name); outputs.append(f'figures/{name}.png')
    if args.video:
        mp4 = args.media / f'{args.id}_resume_mission.mp4'
        video(seeds[0], mp4); outputs.append(f'media/{mp4.name}')
    return dict(measured=measured, per_seed=rows, outputs=outputs)


def main(argv=None):
    ap = argparse.ArgumentParser(); ap.add_argument('--split', choices=('tuning', 'heldout'), default='tuning'); ap.add_argument('--video', action='store_true')
    a = ap.parse_args(argv)
    entry = json.loads((HERE / 'acceptance.json').read_text())['FR17']
    args = argparse.Namespace(id='FR17', split=a.split, video=a.video, entry=entry, stage=HERE, figures=HERE / 'figures', media=HERE / 'media')
    out = run(args)
    print(json.dumps(out['measured'], indent=1, default=float))


if __name__ == '__main__':
    main()
