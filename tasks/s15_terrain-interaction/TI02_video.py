"""TI02 demonstration video only: tuning seed 0 through task_TI02.run with --video semantics (one walk, 4x time-lapse).
Run under the render lock: flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s15_terrain-interaction/TI02_video.py
Figures go to a scratch folder so the held-out figures written by run.py stay as they are."""
import argparse
import importlib.util
import json
import pathlib
import sys
import tempfile

HERE = pathlib.Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'skills' / 'motionlab').is_dir())
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(ROOT / 'skills'))
spec = importlib.util.spec_from_file_location('task_TI02', HERE / 'task_TI02.py')
mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
entry = json.loads((HERE / 'acceptance.json').read_text())['TI02']
entry = dict(entry, tuning_seeds=[entry['tuning_seeds'][0]])
args = argparse.Namespace(id='TI02', split='tuning', video=True, entry=entry, stage=HERE, figures=pathlib.Path(tempfile.mkdtemp()),
                          media=HERE / 'media')
print(mod.run(args)['outputs'])
