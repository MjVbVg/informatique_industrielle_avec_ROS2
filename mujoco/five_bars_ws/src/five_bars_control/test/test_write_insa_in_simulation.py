"""Validation de bout en bout : le robot simulé écrit bien « INSA ».

Lance write.launch.py tel quel (simulation MuJoCo + ros2_control + pen_controller + writer +
pen_trace), sans fenêtre (rviz:=false, use_viewer:=false), puis compare la position de la
pointe du stylo dans la SIMULATION (/five_bars/sim/pen_position, vérité terrain MuJoCo)
avec les traits d'insa.yaml.
Durée : ≈ 3 s de démarrage + 3 s de start_delay + 23 s d'écriture.
"""

import math
import time
import unittest

from geometry_msgs.msg import Point, PointStamped
import launch
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
from project_config import distance_to_segment, INSA, share_file, waypoints
import pytest
import rclpy
from std_msgs.msg import Bool

HOME_MM = (73.45, 202.2)
WAYPOINTS = waypoints(INSA["points"])
CORNERS = [HOME_MM] + [p for p, _ in WAYPOINTS]
STROKES = [
    (CORNERS[i], CORNERS[i + 1]) for i, (_, down) in enumerate(WAYPOINTS) if down
]  # traits stylo baissé
TOLERANCE_MM = 1.0  # écart toléré entre le stylo simulé et le trait
COVER_STEP_MM = 0.5  # finesse de la vérification « trait entièrement écrit »
TIMEOUT = 90.0  # s


@pytest.mark.launch_test
def generate_test_description():
    write = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            share_file("five_bars_control", "launch", "write.launch.py")
        ),
        launch_arguments={"rviz": "false", "use_viewer": "false"}.items(),
    )
    return launch.LaunchDescription([write, launch_testing.actions.ReadyToTest()])


class TestWriteInsaInSimulation(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        node = cls.node = rclpy.create_node("test_write_insa")
        cls.pen_down = None
        cls.samples = []  # [(x mm, y mm, stylo baissé ?)] : position réelle du stylo simulé
        cls.targets = []
        node.create_subscription(Bool, "/pen_down", lambda m: setattr(cls, "pen_down", m.data), 10)
        node.create_subscription(
            Point, "/pen_target", lambda m: cls.targets.append((m.x * 1000, m.y * 1000)), 100
        )
        node.create_subscription(
            PointStamped,
            "/five_bars/sim/pen_position",
            lambda m: cls.samples.append((m.point.x * 1000, m.point.y * 1000, bool(cls.pen_down))),
            100,
        )
        # Fin : le dernier point a été envoyé et le stylo simulé y est arrivé.
        last = WAYPOINTS[-1][0]
        end = time.time() + TIMEOUT
        cls.finished = False
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
            if (
                cls.targets
                and math.dist(cls.targets[-1], last) < 1e-6
                and cls.samples
                and math.dist(cls.samples[-1][:2], last) < TOLERANCE_MM
            ):
                cls.finished = True
                break
        tail = time.time() + 0.5
        while time.time() < tail:
            rclpy.spin_once(node, timeout_sec=0.05)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    # ------------------------------------------------------------------- tests
    def test_writing_finishes(self):
        self.assertTrue(self.samples, "aucune position de stylo reçue de la simulation")
        last = self.samples[-1][:2] if self.samples else None
        self.assertTrue(
            self.finished,
            f"écriture non terminée en {TIMEOUT:.0f} s : dernier stylo simulé {last} mm, "
            f"{len(self.targets)} cibles reçues de writer",
        )

    def test_pen_down_only_on_letters(self):
        written = [(x, y) for x, y, down in self.samples if down]
        self.assertTrue(written, "le stylo n'a jamais été baissé")
        worst, where = 0.0, None
        for p in written:
            d = min(distance_to_segment(p, a, b) for a, b in STROKES)
            if d > worst:
                worst, where = d, p
        self.assertLess(
            worst,
            TOLERANCE_MM,
            (
                f"stylo baissé à {worst:.2f} mm des lettres, en "
                f"({where[0]:.2f}, {where[1]:.2f}) mm"
                if where
                else ""
            ),
        )

    def test_every_stroke_is_fully_written(self):
        written = [(x, y) for x, y, down in self.samples if down]
        missing = []
        for a, b in STROKES:
            n = max(1, int(math.dist(a, b) / COVER_STEP_MM))
            for k in range(n + 1):
                p = (a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)
                if not any(math.dist(p, w) < TOLERANCE_MM for w in written):
                    missing.append((a, b, p))
                    break
        self.assertEqual(
            missing,
            [],
            "trait(s) pas entièrement écrit(s) : "
            + "; ".join(
                f"{a} -> {b} mm, trou vers ({p[0]:.1f}, {p[1]:.1f})" for a, b, p in missing
            ),
        )
