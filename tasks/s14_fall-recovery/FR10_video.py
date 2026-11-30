"""FR10 demonstration video: held-out seed 1000, rendered once (run under flock /tmp/go2_render.lock).
usage: python FR10_video.py"""
import json
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import task_FR10 as T  # noqa: E402

if __name__ == '__main__':
    acc = json.load(open(HERE / 'acceptance.json'))
    entry = acc['FR10'] if 'FR10' in acc else acc['tasks']['FR10']
    seed = entry['heldout_seeds'][0]
    (HERE / 'media').mkdir(exist_ok=True)
    r = T.video(seed, entry.get('conditions'), HERE / 'media' / 'FR10_recover_back.mp4', HERE / 'figures' / 'FR10_recover_back_frames.png')
    print(r['status'], r['metrics']['recovery_s'], r['metrics']['side'])
