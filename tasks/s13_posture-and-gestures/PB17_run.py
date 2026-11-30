#!/usr/bin/env python3
"""PB17 runner: run.py with Recorder.close() returning a str, because task_PB17.py stores that path in per_seed and json cannot
write a PosixPath. The task file stays as frozen (its bytes are part of the held-out hash). usage: as run.py, e.g.
python PB17_run.py PB17 --split heldout --video"""
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'skills' / 'motionlab').is_dir())
sys.path.insert(0, str(ROOT / 'skills'))
sys.path.insert(0, str(HERE))
import motionlab  # noqa: E402
import sim  # noqa: E402

_close = sim.Recorder.close
sim.Recorder.close = lambda self, *a, **k: str(_close(self, *a, **k))

if __name__ == '__main__':
    motionlab.stage_main(HERE)
