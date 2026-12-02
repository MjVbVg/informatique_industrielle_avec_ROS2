"""Modèles géométriques DIRECT et INVERSE du système 5 barres.

Les tests test/test_kinematics.py comparent ces fonctions à la simulation MuJoCo
(headless). Même algorithme que src/kinematics.cpp : intersections de cercles.

Conventions (schéma cinématique du cours, repère R0) :
  * A1 = (0, 0) : axe du moteur gauche ; A5 = (l0, 0) : axe du moteur droit ;
  * q1 : angle ABSOLU (par rapport à x0) du bras gauche A1A2  (|A1A2| = l1) ;
  * q4 : angle ABSOLU (par rapport à x0) du bras droit  A5A4  (|A5A4| = l4) ;
  * avant-bras gauche A2A3 (l2), avant-bras droit A4A3 (l3), fermés en A3 ;
  * le stylo est fixé sur l'avant-bras gauche (link2), DÉCALÉ par rapport à A3 :
        P = A3 + pen_dx * u2 + pen_dy * v2
    avec u2 = (A3 - A2) / l2 et v2 = u2 tourné de +90° (vers la gauche de A2->A3).
  * toutes les longueurs en mètres, les angles en radians.

Mode d'assemblage attendu (celui du robot, du schéma et de la simulation) :
  * modèle direct : A3 est à GAUCHE du vecteur A2->A4 (le coude A3 "vers le haut",
    loin du bâti) ;
  * modèle inverse : A2 est à GAUCHE du vecteur A1->P (bras gauche "coude à gauche")
    et A4 est à DROITE du vecteur A5->A3 (bras droit "coude à droite").
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Tuple

Vec2 = Tuple[float, float]


def _circle_intersection(c0: Vec2, r0: float, c1: Vec2, r1: float) -> Optional[Tuple[Vec2, Vec2]]:
    """Intersections des cercles (c0, r0) et (c1, r1).

    :return: (gauche, droite) : `gauche` est à GAUCHE du vecteur c0 -> c1, `droite` à
             DROITE ; None si les cercles ne se coupent pas.
    """
    dx, dy = c1[0] - c0[0], c1[1] - c0[1]
    dist = math.hypot(dx, dy)
    if dist <= 0.0 or dist > r0 + r1 or dist < abs(r0 - r1):
        return None
    ux, uy = dx / dist, dy / dist                          # direction c0 -> c1
    a = (r0 * r0 - r1 * r1 + dist * dist) / (2.0 * dist)   # position le long de u
    h = math.sqrt(max(r0 * r0 - a * a, 0.0))               # écart perpendiculaire
    mx, my = c0[0] + a * ux, c0[1] + a * uy
    return (mx - h * uy, my + h * ux), (mx + h * uy, my - h * ux)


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

    Indice : le stylo étant rigidement lié à link2, la chaîne A1 -> A2 -> P est un
    bras plan à 2 segments de longueurs l1 et |A2P|. Une fois A2 trouvé, on en déduit
    A3, puis A4 (et q4) par la chaîne droite A5 -> A4 -> A3.
    """
    g = geometry
    p = (x, y)

    # Dans le repère de link2 (origine A2, axe x vers A3), le stylo est en (l2 + pen_dx, pen_dy).
    r_a2p = math.hypot(g.l2 + g.pen_dx, g.pen_dy)    # |A2P|
    beta = math.atan2(g.pen_dy, g.l2 + g.pen_dx)     # angle de A2->A3 vers A2->P

    # A2 : à l1 de A1 et à |A2P| de P, à GAUCHE du vecteur A1 -> P.
    a2s = _circle_intersection((0.0, 0.0), g.l1, p, r_a2p)
    if a2s is None:
        return None
    a2 = a2s[0]

    # A3 : la direction A2 -> A3 est la direction A2 -> P tournée de -beta.
    theta2 = math.atan2(y - a2[1], x - a2[0]) - beta
    a3 = (a2[0] + g.l2 * math.cos(theta2), a2[1] + g.l2 * math.sin(theta2))

    # A4 : à l4 de A5 et à l3 de A3, à DROITE du vecteur A5 -> A3.
    a4s = _circle_intersection((g.l0, 0.0), g.l4, a3, g.l3)
    if a4s is None:
        return None
    a4 = a4s[1]

    return math.atan2(a2[1], a2[0]), math.atan2(a4[1], a4[0] - g.l0)
