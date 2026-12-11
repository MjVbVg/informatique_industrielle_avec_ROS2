"""La documentation du projet 5 barres compile sans avertissement Sphinx.

Toute la doc est compilée (les liens entre pages en dépendent), mais seuls les avertissements
des pages du projet comptent : les chapitres du cours ont les leurs, dont certains voulus
(exemple de fichier mal formé dans le chapitre 4).
"""

import importlib.util
import subprocess
import sys

from doc_paths import PAGES_DIR_NAME, SOURCE
import pytest

EXTENSIONS = ("sphinx", "sphinx_copybutton", "sphinx_tabs", "sphinx_rtd_theme", "myst_parser",
              "sphinx_design")


def test_project_pages_build_without_warnings(tmp_path):
    missing = [m for m in EXTENSIONS if importlib.util.find_spec(m) is None]
    if missing:
        pytest.skip(f"paquets manquants : {missing} (pip install -r requirements.txt)")
    warnings_file = tmp_path / "warnings.txt"
    subprocess.run([sys.executable, "-m", "sphinx", "-E", "-q", "-b", "html", "-w", str(warnings_file),
                    SOURCE, str(tmp_path / "html")], check=True, capture_output=True)
    ours = [line.split(f"{PAGES_DIR_NAME}/", 1)[1]
            for line in warnings_file.read_text().splitlines() if f"{PAGES_DIR_NAME}/" in line]
    assert ours == [], f"{len(ours)} avertissement(s) Sphinx dans les pages du projet :\n" + "\n".join(ours)
