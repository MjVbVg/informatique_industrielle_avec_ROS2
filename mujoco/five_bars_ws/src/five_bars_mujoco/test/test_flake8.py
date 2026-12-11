"""Test de style : flake8 (PEP 8) sur tout le paquet (outil ament_flake8 de ROS 2)."""

import os

from ament_flake8.main import main_with_errors
import pytest

# Configuration commune du projet (five_bars_ws/ament_flake8.ini)
CONFIG = os.path.join(os.path.dirname(__file__), "..", "..", "..", "ament_flake8.ini")


@pytest.mark.flake8
@pytest.mark.linter
def test_flake8():
    rc, errors = main_with_errors(argv=["--config", CONFIG])
    assert rc == 0, "Found %d code style errors / warnings:\n" % len(errors) + "\n".join(errors)
