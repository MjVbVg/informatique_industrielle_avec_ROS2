"""Configuration Sphinx pour la correction orthographique de la doc du projet 5 barres.

Reprend source/conf.py tel quel, puis ajoute sphinxcontrib.spelling (dictionnaire français
hunspell via PyEnchant). Seules les pages du projet 5 barres (p00_5_bars_...) sont vérifiées.
Lancement : voir tests/test_spelling.py.
"""
import os

HERE = os.path.dirname(os.path.abspath(__file__))
SOURCE = os.path.normpath(os.path.join(HERE, "..", "..", "source"))

with open(os.path.join(SOURCE, "conf.py")) as _f:
    exec(compile(_f.read(), os.path.join(SOURCE, "conf.py"), "exec"))

# Les chemins relatifs de conf.py sont relatifs à source/, pas à ce dossier.
templates_path = [os.path.join(SOURCE, p) for p in globals().get("templates_path", [])]
html_static_path = [os.path.join(SOURCE, p) for p in globals().get("html_static_path", [])]

extensions = list(extensions) + ["sphinxcontrib.spelling"]
spelling_lang = "fr"
spelling_word_list_filename = os.path.join(HERE, "mots_du_projet.txt")
spelling_show_suggestions = True
spelling_warning = True
spelling_ignore_pypi_package_names = False
spelling_ignore_acronyms = True        # ROS, URDF, MGI…
spelling_ignore_python_builtins = True
spelling_ignore_importable_modules = True
# Ne vérifier que les pages du projet 5 barres
spelling_exclude_patterns = ["c0*/**", "c0*", "cxx*/**", "p01_*/**", "index.rst", "README.rst"]
