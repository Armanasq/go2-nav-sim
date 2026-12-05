import shutil
import subprocess
from pathlib import Path

import pytest


ROOT = Path(__file__).resolve().parents[3]


@pytest.fixture
def launcher(tmp_path):
    scripts = tmp_path / "scripts"
    scripts.mkdir()
    target = scripts / "run_mission.sh"
    shutil.copyfile(ROOT / "scripts/run_mission.sh", target)
    (tmp_path / "env.sh").write_text("return 99\n", encoding="utf-8")
    up = scripts / "up.sh"
    up.write_text("#!/bin/sh\ntouch up-called\n", encoding="utf-8")
    up.chmod(0o755)
    return target


def test_script_syntax(launcher):
    subprocess.run(["bash", "-n", str(launcher)], check=True)


def test_existing_bag_is_not_modified(launcher):
    root = launcher.parent.parent
    bag = root / "existing"
    bag.mkdir()
    marker = bag / "metadata.yaml"
    marker.write_text("original", encoding="utf-8")
    result = subprocess.run(["bash", str(launcher), str(bag)], capture_output=True, text=True)
    assert result.returncode != 0
    assert "already exists" in result.stderr
    assert marker.read_text(encoding="utf-8") == "original"
    assert not (root / "up-called").exists()


def test_environment_failure_prevents_bringup(launcher):
    root = launcher.parent.parent
    result = subprocess.run(["bash", str(launcher), "new-bag"], capture_output=True)
    assert result.returncode != 0
    assert not (root / "up-called").exists()
