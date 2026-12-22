#!/usr/bin/env python3
"""Écrire INSA sur le robot RÉEL, posture « bras droit replié ».

Sur le robot réel, les moteurs sont montés avec la position 0 bras verticaux : le bras
droit ne peut pas s'ouvrir vers l'extérieur (zone morte de l'AX-12A), donc la posture
habituelle de pen_controller (q4 < 90°) est inatteignable pour INSA. Ce nœud écrit INSA
dans l'autre posture, bras droit replié vers la gauche (q1 et q4 > 90°) :

  * lit les points de config/insa.yaml (mm), les met à l'échelle et les place ;
  * calcule les angles par Newton sur le modèle direct, de proche en proche, ce qui garde
    la même posture tout le long ;
  * vérifie tout avant de bouger (débattements, sauts) : sinon, aucune commande ;
  * publie directement sur /forward_position_controller/commands (pas de pen_controller,
    qui ne connaît que l'autre posture), et l'état du stylo sur /pen_down.

Paramètres : scale (0.8), origin_x / origin_y (coin bas-gauche, m), step_mm (1.0),
step_period (0.3 s), travel_time (8 s), start_delay (3 s), dry_run (false).
Lancé par real.launch.py drawing:=insa, qui autorise alors q4 jusqu'à 200° dans dxl_bridge.
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from five_bars_kinematics.kinematics import forward_kinematics, Geometry
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float64MultiArray
import yaml

Q1_LIMITS = (math.radians(95.0), math.radians(168.0))
Q4_LIMITS = (math.radians(95.0), math.radians(212.0))
Q4_FOLDED_MIN_DEG = 140     # posture « bras droit replié » : q4 au-delà de 140° au départ
MAX_JUMP = math.radians(3.0)


def load_geometry():
    share = get_package_share_directory("five_bars_description")
    with open(os.path.join(share, "config", "geometry.yaml")) as f:
        g = yaml.safe_load(f)["geometry"]
    return Geometry(**{n: float(g[n]) for n in Geometry.__dataclass_fields__})


def load_insa_points():
    """Points d'insa.yaml : liste de (x, y, stylo) en mm."""
    share = get_package_share_directory("five_bars_control")
    with open(os.path.join(share, "config", "insa.yaml")) as f:
        flat = yaml.safe_load(f)["writer"]["ros__parameters"]["points"]
    return [tuple(float(v) for v in flat[i:i + 3]) for i in range(0, len(flat), 3)]


def place(points_mm, scale, origin):
    """Met à l'échelle et place les points : coin bas-gauche du dessin en origin (m)."""
    x_min = min(p[0] for p in points_mm)
    y_min = min(p[1] for p in points_mm)
    return [(origin[0] + scale * (x - x_min) / 1000.0,
             origin[1] + scale * (y - y_min) / 1000.0, pen) for x, y, pen in points_mm]


def densify(points, step):
    """Un point tous les step (m) sur chaque segment ; garde l'état du stylo du segment."""
    out = [points[0]]
    for (xa, ya, _), (xb, yb, pen) in zip(points, points[1:]):
        n = max(1, int(round(math.hypot(xb - xa, yb - ya) / step)))
        out += [(xa + i / n * (xb - xa), ya + i / n * (yb - ya), pen) for i in range(1, n + 1)]
    return out


def solve(x, y, q, geometry):
    """Newton (jacobien numérique) depuis q : angles (q1, q4) du point (x, y), même posture."""
    def fk(a):
        return forward_kinematics(a[0], a[1], geometry)

    for _ in range(50):
        p = fk(q)
        if p is None:
            return None
        ex, ey = x - p[0], y - p[1]
        if math.hypot(ex, ey) < 1e-5:
            return q
        h = 1e-6
        pa, pb = fk((q[0] + h, q[1])), fk((q[0], q[1] + h))
        if pa is None or pb is None:
            return None
        j11, j21 = (pa[0] - p[0]) / h, (pa[1] - p[1]) / h
        j12, j22 = (pb[0] - p[0]) / h, (pb[1] - p[1]) / h
        det = j11 * j22 - j12 * j21
        if abs(det) < 1e-9:
            return None
        q = (q[0] + (j22 * ex - j12 * ey) / det, q[1] + (-j21 * ex + j11 * ey) / det)
    return None


def start_posture(x, y, geometry):
    """Posture repliée la plus proche du point (grille de 1°), affinée par Newton."""
    best = None
    for a in range(95, 169):
        for b in range(Q4_FOLDED_MIN_DEG, 213):
            q = (math.radians(a), math.radians(b))
            p = forward_kinematics(q[0], q[1], geometry)
            if p is not None:
                d = math.hypot(p[0] - x, p[1] - y)
                if best is None or d < best[0]:
                    best = (d, q)
    return solve(x, y, best[1], geometry) if best else None


def plan(points, geometry):
    """Angles de chaque point, ou (None, message) si un point est impossible."""
    q = start_posture(points[0][0], points[0][1], geometry)
    traj = []
    for x, y, pen in points:
        q = solve(x, y, q, geometry) if q else None
        if q is None or not (Q1_LIMITS[0] <= q[0] <= Q1_LIMITS[1]
                             and Q4_LIMITS[0] <= q[1] <= Q4_LIMITS[1]):
            return None, f"point ({x:.4f}, {y:.4f}) m inatteignable dans la posture repliée"
        if traj and max(abs(q[0] - traj[-1][0]), abs(q[1] - traj[-1][1])) > MAX_JUMP:
            return None, f"saut d'angle trop grand au point ({x:.4f}, {y:.4f}) m"
        traj.append((q[0], q[1], pen))
    return traj, ""


class InsaReel(Node):

    def __init__(self):
        super().__init__("insa_reel")
        scale = float(self.declare_parameter("scale", 0.8).value)
        # Par défaut : dessin centré dans la zone de 67.5 x 25 mm validée (coin -20, 148 mm)
        origin = (float(self.declare_parameter(
                      "origin_x", -0.020 + (1.0 - scale) * 0.0675 / 2).value),
                  float(self.declare_parameter(
                      "origin_y", 0.148 + (1.0 - scale) * 0.025 / 2).value))
        step = float(self.declare_parameter("step_mm", 1.0).value) / 1000.0
        self.step_period = float(self.declare_parameter("step_period", 0.3).value)
        self.travel_time = float(self.declare_parameter("travel_time", 8.0).value)
        start_delay = float(self.declare_parameter("start_delay", 3.0).value)
        dry_run = bool(self.declare_parameter("dry_run", False).value)

        points = densify(place(load_insa_points(), scale, origin), step)
        self.traj, error = plan(points, load_geometry())
        self.done = False
        if self.traj is None:
            self.get_logger().error(f"{error} : aucune commande envoyée.")
            self.done = True
            return
        q1s = [math.degrees(a) for a, _, _ in self.traj]
        q4s = [math.degrees(b) for _, b, _ in self.traj]
        self.get_logger().info(
            f"INSA à l'échelle {scale:.2f}, coin ({origin[0]:.3f}, {origin[1]:.3f}) m : "
            f"{len(self.traj)} points, q1 {min(q1s):.0f}..{max(q1s):.0f}°, "
            f"q4 {min(q4s):.0f}..{max(q4s):.0f}°")
        if dry_run:
            self.get_logger().info("dry_run : rien n'est envoyé.")
            self.done = True
            return

        self.cmd_pub = self.create_publisher(
            Float64MultiArray, "/forward_position_controller/commands", 10)
        self.pen_pub = self.create_publisher(Bool, "/pen_down", 10)
        self.index = 0
        self.timer = self.create_timer(start_delay, self.step)

    def step(self):
        q1, q4, pen = self.traj[self.index]
        self.cmd_pub.publish(Float64MultiArray(data=[q1, q4]))
        self.pen_pub.publish(Bool(data=pen > 0.5))
        self.destroy_timer(self.timer)
        self.index += 1
        if self.index >= len(self.traj):
            self.get_logger().info("INSA terminé.")
            self.done = True
            return
        # Le premier point est loin (position de départ) : on laisse le temps d'y aller
        period = self.travel_time if self.index == 1 else self.step_period
        self.timer = self.create_timer(period, self.step)


def main():
    rclpy.init()
    node = InsaReel()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
