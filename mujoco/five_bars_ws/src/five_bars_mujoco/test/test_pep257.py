"""Test de style : format des docstrings (PEP 257), outil ament_pep257 de ROS 2.

D213 ignoré : le projet met le résumé sur la première ligne de la docstring.
"""

from ament_pep257.main import main
import pytest


@pytest.mark.linter
@pytest.mark.pep257
def test_pep257():
    rc = main(argv=[".", "test", "--add-ignore", "D213"])
    assert rc == 0, "Found code style errors / warnings"
