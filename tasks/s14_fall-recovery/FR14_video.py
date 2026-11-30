"""FR14 demonstration video from a finished held-out run: re-renders the side or back repeat with the earliest push (no new measurement).
usage: flock /tmp/go2_render.lock python FR14_video.py [heldout|tuning]"""
import json, pathlib, sys
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import FR14_figs as F

split = sys.argv[1] if len(sys.argv) > 1 else 'heldout'
res = json.loads((HERE / 'results' / ('FR14.json' if split == 'heldout' else 'FR14-tuning.json')).read_text())
cond = json.loads((HERE / 'acceptance.json').read_text())['FR14']['conditions']
name = 'FR14_push_recovery' + ('' if split == 'heldout' else '_tuning')
print(F.video(type('A', (), dict(media=HERE / 'media'))(), res['details']['per_repeat'], cond, name))
