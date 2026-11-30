#!/usr/bin/env python3
"""Stage runner. usage: python run.py <id>|all [--split tuning|heldout] [--video]
Dispatches each id to task_<id>.py (dots become underscores), judges its measured values against acceptance.json and writes
results/<id>.json (held-out) or results/<id>-tuning.json. Wrap --video runs in flock /tmp/go2_render.lock."""
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'skills' / 'motionlab').is_dir())
sys.path.insert(0, str(ROOT / 'skills'))
sys.path.insert(0, str(HERE))
import motionlab  # noqa: E402

if __name__ == '__main__':
    motionlab.stage_main(HERE)
