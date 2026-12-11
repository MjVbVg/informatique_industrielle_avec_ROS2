"""Orthographe des pages du projet 5 barres (sphinxcontrib-spelling, dictionnaire français).

Le texte est vérifié, pas le code : les blocs de code et les ``littéraux`` sont ignorés.
Les termes techniques acceptés sont dans spelling/mots_du_projet.txt (un mot par ligne).
Prérequis : paquet système hunspell-fr (dictionnaire) et pip install sphinxcontrib-spelling.
"""

import importlib.util
import os
import subprocess
import sys

from doc_paths import PAGES_DIR_NAME, SOURCE, TESTS
import pytest


def test_project_pages_spelling(tmp_path):
    if importlib.util.find_spec("sphinxcontrib.spelling") is None:
        pytest.skip("pip install sphinxcontrib-spelling")
    enchant = pytest.importorskip("enchant")
    if not enchant.dict_exists("fr"):
        pytest.skip("dictionnaire français absent (sudo apt install hunspell-fr)")
    out = tmp_path / "spelling"
    subprocess.run([sys.executable, "-m", "sphinx", "-E", "-q", "-b", "spelling",
                    "-c", os.path.join(TESTS, "spelling"), SOURCE, str(out)],
                   check=False, capture_output=True)
    faults = []
    for path in sorted((out / PAGES_DIR_NAME).glob("*.spelling")):
        for line in path.read_text().splitlines():
            # format : chemin/page.rst:ligne: (mot) ["suggestion", ...] contexte
            location, _, rest = line.partition(": ")
            page_line = location.split(f"{PAGES_DIR_NAME}/", 1)[-1]
            word, _, suggestions = rest.partition(") ")
            suggestions = suggestions.split("]")[0] + "]" if suggestions.startswith("[") else ""
            faults.append(f"{page_line} : « {word.lstrip('(')} » {suggestions}")
    assert faults == [], f"{len(faults)} mot(s) inconnu(s) (faute, ou terme à ajouter à " \
                         "spelling/mots_du_projet.txt) :\n" + "\n".join(faults)
