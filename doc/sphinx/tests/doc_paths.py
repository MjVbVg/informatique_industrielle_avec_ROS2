"""Chemins communs aux tests de la documentation."""

import os

TESTS = os.path.dirname(os.path.abspath(__file__))
DOC = os.path.dirname(TESTS)                       # doc/sphinx
SOURCE = os.path.join(DOC, "source")
REPO = os.path.normpath(os.path.join(DOC, "..", ".."))
WS_SRC = os.path.join(REPO, "mujoco", "five_bars_ws", "src")

# Pages du projet 5 barres : les seules vérifiées (les autres chapitres sont ceux du cours)
PAGES_DIR_NAME = "p00_5_bars_system_pencil_holder_with_rpi_and_dynamixel"
PAGES_DIR = os.path.join(SOURCE, PAGES_DIR_NAME)
PAGES = sorted(os.path.join(PAGES_DIR, f) for f in os.listdir(PAGES_DIR) if f.endswith(".rst"))


def read(path):
    with open(path, encoding="utf-8") as f:
        return f.read()


def short(path):
    return os.path.relpath(path, SOURCE)
