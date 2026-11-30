"""Makes `import motionlab` work for `python -m pytest -q skills` from the repository root."""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
