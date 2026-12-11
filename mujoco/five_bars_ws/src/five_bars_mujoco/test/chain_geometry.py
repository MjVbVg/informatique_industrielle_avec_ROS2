"""Calculs géométriques indépendants de FiveBarsSim, pour juger les nœuds qui s'en servent.

À partir des QUATRE angles (q1, joint_A2, q4, joint_A4) et des longueurs, on place A3 par la
chaîne gauche (A1 -> A2 -> A3) et par la chaîne droite (A5 -> A4 -> A3) : une chaîne fermée
donne deux fois le même point. Le stylo se place par la chaîne gauche (il est porté par link2).
Aucune résolution de fermeture ici : seulement des sommes de vecteurs.
"""

import math

from five_bars_mujoco.sim import default_model_path, FiveBarsGeometry
import mujoco
import numpy as np

_MODEL = mujoco.MjModel.from_xml_path(default_model_path())
GEOMETRY = FiveBarsGeometry.from_model(_MODEL)
HOME_QPOS = dict(
    zip(
        ("joint_q1", "joint_A2", "joint_q4", "joint_A4"),
        (float(v) for v in _MODEL.key("home").qpos),
    )
)
Q1_RANGE = tuple(float(v) for v in _MODEL.jnt_range[_MODEL.joint("joint_q1").id])
Q4_RANGE = tuple(float(v) for v in _MODEL.jnt_range[_MODEL.joint("joint_q4").id])


def _unit(angle):
    return np.array([math.cos(angle), math.sin(angle)])


def a3_left(q):
    """A3 par la chaîne gauche. q : dict des 4 angles (rad)."""
    g = GEOMETRY
    return g.l1 * _unit(q["joint_q1"]) + g.l2 * _unit(q["joint_q1"] + q["joint_A2"])


def a3_right(q):
    """A3 par la chaîne droite."""
    g = GEOMETRY
    return (
        np.array([g.l0, 0.0])
        + g.l4 * _unit(q["joint_q4"])
        + g.l3 * _unit(q["joint_q4"] + q["joint_A4"])
    )


def closure_gap(q):
    """Écart (m) entre les deux A3 : nul si la chaîne est fermée."""
    return float(np.linalg.norm(a3_left(q) - a3_right(q)))


def pen_xy(q):
    """Pointe du stylo (x, y) : A3 + pen_dx le long de A2 -> A3 + pen_dy à sa gauche."""
    g = GEOMETRY
    theta2 = q["joint_q1"] + q["joint_A2"]
    u2 = _unit(theta2)
    v2 = _unit(theta2 + math.pi / 2)
    return a3_left(q) + g.pen_dx * u2 + g.pen_dy * v2


def as_dict(joint_state):
    """sensor_msgs/JointState -> dict nom -> position."""
    return dict(zip(joint_state.name, joint_state.position))
