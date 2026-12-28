# Copyright 2026 Gaurav
#
# Licensed under GPL-3.0-only.

from pathlib import Path
import subprocess
import sys

import ament_flake8
import pytest


@pytest.mark.linter
@pytest.mark.flake8
def test_flake8():
    package_dir = Path(__file__).resolve().parent.parent
    config = Path(ament_flake8.__file__).parent / 'configuration' / 'ament_flake8.ini'
    result = subprocess.run(
        [sys.executable, '-m', 'flake8', '--config', str(config), '--jobs', '1', '.'],
        cwd=package_dir,
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, result.stdout + result.stderr
