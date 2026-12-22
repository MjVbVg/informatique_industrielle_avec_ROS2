"""Modèles géométriques direct et inverse du système 5 barres."""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Tuple

Vec2 = Tuple[float, float]


def _circle_intersection(c0: Vec2, r0: float, c1: Vec2, r1: float) -> Optional[Tuple[Vec2, Vec2]]:
    dx, dy = c1[0] - c0[0], c1[1] - c0[1]
    dist = math.hypot(dx, dy)
    if dist <= 0.0 or dist > r0 + r1 or dist < abs(r0 - r1):
        return None
    ux, uy = dx / dist, dy / dist                          # direction c0 -> c1
    a = (r0 * r0 - r1 * r1 + dist * dist) / (2.0 * dist)   # position le long de u
    h = math.sqrt(max(r0 * r0 - a * a, 0.0))               # écart perpendiculaire
    mx, my = c0[0] + a * ux, c0[1] + a * uy
    return (mx - h * uy, my + h * ux), (mx + h * uy, my - h * ux)


def _demi_angle(a: float, b: float, c: float, signe: int) -> Optional[float]:
    """Résout a*cos(q) + b*sin(q) = c par la tangente de l'arc moitié (t = tan(q/2)).

    :param signe: +1 pour la racine "plus", -1 pour la racine "moins"
    :return: q dans ]-pi, pi], ou None si delta = a² + b² - c² < 0 (pas de solution).
    """
    delta = a * a + b * b - c * c
    if delta < 0.0:
        return None
    q = 2.0 * math.atan2(b + signe * math.sqrt(delta), c + a)
    return math.atan2(math.sin(q), math.cos(q))  # 2*atan2 peut donner jusqu'à ±2*pi


@dataclass(frozen=True)
class Geometry:
    """Paramètres géométriques (m). Voir five_bars_description/config/geometry.yaml."""

    l0: float
    l1: float
    l2: float
    l3: float
    l4: float
    pen_dx: float
    pen_dy: float


def forward_kinematics(q1: float, q4: float, geometry: Geometry) -> Optional[Tuple[float, float]]:
    """Modèle géométrique direct.

    :param q1: angle absolu du bras gauche (rad)
    :param q4: angle absolu du bras droit (rad)
    :param geometry: paramètres géométriques
    :return: (x, y) de la pointe du stylo dans R0 (m), ou None si la chaîne ne
             peut pas se fermer pour ces angles (|A2A4| > l2 + l3 ou < |l2 - l3|).
    """
    g = geometry
    a2 = (g.l1 * math.cos(q1), g.l1 * math.sin(q1))
    a4 = (g.l0 + g.l4 * math.cos(q4), g.l4 * math.sin(q4))

    # A3 : à l2 de A2 et à l3 de A4, à GAUCHE du vecteur A2 -> A4.
    a3s = _circle_intersection(a2, g.l2, a4, g.l3)
    if a3s is None:
        return None
    a3 = a3s[0]

    # Stylo : P = A3 + pen_dx * u2 + pen_dy * v2
    u2x, u2y = (a3[0] - a2[0]) / g.l2, (a3[1] - a2[1]) / g.l2
    return (a3[0] + g.pen_dx * u2x - g.pen_dy * u2y,
            a3[1] + g.pen_dx * u2y + g.pen_dy * u2x)


def inverse_kinematics(x: float, y: float, geometry: Geometry) -> Optional[Tuple[float, float]]:
    """Modèle géométrique inverse.

    :param x: abscisse de la pointe du stylo dans R0 (m)
    :param y: ordonnée de la pointe du stylo dans R0 (m)
    :param geometry: paramètres géométriques
    :return: (q1, q4) en rad, dans ]-pi, pi], ou None si le point n'est pas atteignable.

    Méthode de la tangente de l'arc moitié (MGI_pantographe_2 du groupe), configuration
    q1+ / q4- : le stylo étant rigidement lié à link2, la chaîne A1 -> A2 -> P est un
    bras plan à 2 segments de longueurs l1 et |A2P|. On trouve q1, donc A2, puis A3, puis
    q4 par la chaîne droite A5 -> A4 -> A3.
    """
    g = geometry
    L = math.hypot(g.l2 + g.pen_dx, g.pen_dy)
    beta = math.atan2(g.pen_dy, g.l2 + g.pen_dx)
    q1 = _demi_angle(2.0 * g.l1 * x, 2.0 * g.l1 * y, x * x + y * y + g.l1 ** 2 - L ** 2, +1)
    if q1 is None:
        return None
    x2, y2 = g.l1 * math.cos(q1), g.l1 * math.sin(q1)
    q2 = math.atan2(y - y2, x - x2) - beta
    x3, y3 = x2 + g.l2 * math.cos(q2), y2 + g.l2 * math.sin(q2)
    q4 = _demi_angle(2.0 * g.l4 * (x3 - g.l0), 2.0 * g.l4 * y3,
                     (x3 - g.l0) ** 2 + y3 ** 2 + g.l4 ** 2 - g.l3 ** 2, -1)
    if q4 is None:
        return None
    return q1, q4
