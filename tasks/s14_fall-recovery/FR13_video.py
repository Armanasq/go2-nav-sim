"""FR13 video from results/FR13.json (no new held-out run): flock /tmp/go2_render.lock python FR13_video.py"""
import json
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parents[1] / 'skills'))
import FR13_figure as FG  # noqa: E402

if __name__ == '__main__':
    res = json.loads((HERE / 'results' / 'FR13.json').read_text())
    entry = json.loads((HERE / 'acceptance.json').read_text())['FR13']
    print(FG.video(res['per_seed'], entry, HERE / 'media' / 'FR13_slope.mp4'))
