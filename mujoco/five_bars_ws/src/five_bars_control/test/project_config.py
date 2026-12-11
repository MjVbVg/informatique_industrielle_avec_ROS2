"""Configuration du projet pour les tests de five_bars_control.

Tout est lu dans les fichiers installés (geometry.yaml, insa.yaml, drawer.yaml), comme le font
draw.launch.py et write.launch.py : les tests vérifient le robot tel qu'il est vraiment lancé.

Le juge d'atteignabilité est le modèle géométrique inverse Python (five_bars_kinematics),
validé contre MuJoCo par les tests du paquet five_bars_kinematics.
"""

import math
import os

from ament_index_python.packages import get_package_share_directory
from five_bars_kinematics.kinematics import forward_kinematics, Geometry, inverse_kinematics
import yaml

GEOMETRY_KEYS = ("l0", "l1", "l2", "l3", "l4", "pen_dx", "pen_dy")


def share_file(package, *path):
    return os.path.join(get_package_share_directory(package), *path)


def load_yaml(package, *path):
    with open(share_file(package, *path)) as f:
        return yaml.safe_load(f)


_GEOMETRY_YAML = load_yaml("five_bars_description", "config", "geometry.yaml")
GEOMETRY = Geometry(**{k: float(_GEOMETRY_YAML["geometry"][k]) for k in GEOMETRY_KEYS})
Q1_RANGE = tuple(float(v) for v in _GEOMETRY_YAML["limits"]["q1"])  # rad
Q4_RANGE = tuple(float(v) for v in _GEOMETRY_YAML["limits"]["q4"])  # rad
_REF = _GEOMETRY_YAML["reference_configuration"]
HOME_PEN = forward_kinematics(float(_REF["q1"]), float(_REF["q4"]), GEOMETRY)  # (x, y) m

INSA_FILE = share_file("five_bars_control", "config", "insa.yaml")
INSA = load_yaml("five_bars_control", "config", "insa.yaml")["writer"]["ros__parameters"]
DRAWER_FILE = share_file("five_bars_control", "config", "drawer.yaml")
DRAWER = load_yaml("five_bars_control", "config", "drawer.yaml")["drawer"]["ros__parameters"]


def waypoints(points):
    """Convertit [x, y, stylo, ...] (mm) en [((x, y) en mm, stylo baissé ?), ...]."""
    return [((points[i], points[i + 1]), points[i + 2] > 0.5) for i in range(0, len(points), 3)]


def joint_target(x, y):
    """Renvoie les angles (q1, q4) attendus de pen_controller pour (x, y) en m.

    None si pen_controller doit refuser le point.
    """
    q = inverse_kinematics(x, y, GEOMETRY)
    if q is None:
        return None
    if not (Q1_RANGE[0] <= q[0] <= Q1_RANGE[1] and Q4_RANGE[0] <= q[1] <= Q4_RANGE[1]):
        return None
    return q


def pen_controller_parameters():
    """Les paramètres que write.launch.py / draw.launch.py donnent à pen_controller."""
    params = {f"geometry.{k}": getattr(GEOMETRY, k) for k in GEOMETRY_KEYS}
    params.update(
        {
            "limits.q1_min": Q1_RANGE[0],
            "limits.q1_max": Q1_RANGE[1],
            "limits.q4_min": Q4_RANGE[0],
            "limits.q4_max": Q4_RANGE[1],
        }
    )
    return params


def distance_to_segment(p, a, b):
    """Distance du point p au segment [a, b] (mêmes unités)."""
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    n2 = dx * dx + dy * dy
    t = 0.0 if n2 == 0.0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / n2))
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)
