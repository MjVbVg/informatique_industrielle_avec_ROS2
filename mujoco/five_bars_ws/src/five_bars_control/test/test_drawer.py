"""Tests du nœud drawer : les cibles du stylo décrivent un cercle atteignable.

Deux drawer sont lancés :
  * l'un avec config/drawer.yaml (comme draw.launch.py), sur /pen_target ;
  * l'autre SANS paramètres (valeurs par défaut de drawer.cpp, ce qu'on obtient avec
    `ros2 run five_bars_control drawer`), renvoyé sur /test/pen_target_default.
Le test enregistre un tour complet des deux, puis vérifie les points reçus.
Juge d'atteignabilité : project_config.joint_target (ce que pen_controller acceptera).
"""

import math
import time
import unittest

from expected_failure import expected_failure
from geometry_msgs.msg import Point
import launch
import launch_ros.actions
import launch_testing.actions
import numpy as np
from project_config import DRAWER, DRAWER_FILE, joint_target
import pytest
import rclpy

YAML_TOPIC = "/pen_target"
DEFAULT_TOPIC = "/test/pen_target_default"
DEFAULTS = {
    "center_x": 0.07345,
    "center_y": 0.20220,
    "radius": 0.015,
    "period": 6.0,
    "rate_hz": 50.0,
}


@pytest.mark.launch_test
def generate_test_description():
    with_yaml = launch_ros.actions.Node(
        package="five_bars_control", executable="drawer", parameters=[DRAWER_FILE]
    )
    with_defaults = launch_ros.actions.Node(
        package="five_bars_control",
        executable="drawer",
        name="drawer_default",
        remappings=[("/pen_target", DEFAULT_TOPIC)],
    )
    return launch.LaunchDescription(
        [with_yaml, with_defaults, launch_testing.actions.ReadyToTest()]
    )


class TestDrawer(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("test_drawer")
        cls.points = {YAML_TOPIC: [], DEFAULT_TOPIC: []}  # [(heure de réception, x, y)]
        for topic, store in cls.points.items():
            cls.node.create_subscription(
                Point, topic, lambda m, s=store: s.append((time.monotonic(), m.x, m.y)), 50
            )
        # Attendre le premier point, puis enregistrer un tour complet (+ 10 %)
        end = time.time() + 10.0
        while not all(cls.points.values()) and time.time() < end:
            rclpy.spin_once(cls.node, timeout_sec=0.05)
        for store in cls.points.values():
            store.clear()
        end = time.time() + 1.1 * max(DRAWER["period"], DEFAULTS["period"])
        while time.time() < end:
            rclpy.spin_once(cls.node, timeout_sec=0.01)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def recorded(self, topic):
        data = np.array(self.points[topic])
        self.assertGreater(len(data), 10, f"presque aucun point reçu sur {topic}")
        return data[:, 0], data[:, 1], data[:, 2]

    # ------------------------------------------------------------------- tests
    def test_points_lie_on_configured_circle(self):
        _, x, y = self.recorded(YAML_TOPIC)
        r = np.hypot(x - DRAWER["center_x"], y - DRAWER["center_y"])
        np.testing.assert_allclose(
            r, DRAWER["radius"], atol=1e-9, err_msg="point hors du cercle de drawer.yaml"
        )

    def test_publish_rate(self):
        t, _, _ = self.recorded(YAML_TOPIC)
        rate = (len(t) - 1) / (t[-1] - t[0])
        self.assertAlmostEqual(
            rate,
            DRAWER["rate_hz"],
            delta=0.2 * DRAWER["rate_hz"],
            msg=f"{rate:.1f} points/s pour rate_hz = {DRAWER['rate_hz']}",
        )

    def test_one_turn_takes_period(self):
        t, x, y = self.recorded(YAML_TOPIC)
        angle = np.unwrap(np.arctan2(y - DRAWER["center_y"], x - DRAWER["center_x"]))
        speed = np.polyfit(t, angle, 1)[0]  # rad/s
        self.assertAlmostEqual(
            speed,
            2.0 * math.pi / DRAWER["period"],
            delta=0.05 * 2.0 * math.pi / DRAWER["period"],
            msg=f"un tour en {2.0 * math.pi / speed:.2f} s au lieu de {DRAWER['period']} s "
            "(signe < 0 : sens horaire)",
        )

    def test_full_turn_is_covered(self):
        _, x, y = self.recorded(YAML_TOPIC)
        angle = np.arctan2(y - DRAWER["center_y"], x - DRAWER["center_x"])
        # Aucun "trou" de plus de 20° sur le tour
        gaps = np.diff(np.sort(np.concatenate([angle, [angle.min() + 2.0 * math.pi]])))
        self.assertLess(math.degrees(gaps.max()), 20.0, "le cercle n'est pas parcouru en entier")

    def test_configured_circle_is_reachable(self):
        _, x, y = self.recorded(YAML_TOPIC)
        refused = [(px, py) for px, py in zip(x, y) if joint_target(px, py) is None]
        self.assertEqual(
            refused,
            [],
            f"{len(refused)} point(s) de drawer.yaml seraient refusés par pen_controller",
        )

    @expected_failure("centre par défaut de drawer.cpp sur home, cercle hors d'atteinte")
    def test_default_circle_is_reachable(self):
        # `ros2 run five_bars_control drawer`, sans fichier de paramètres
        _, x, y = self.recorded(DEFAULT_TOPIC)
        r = np.hypot(x - DEFAULTS["center_x"], y - DEFAULTS["center_y"])
        np.testing.assert_allclose(r, DEFAULTS["radius"], atol=1e-9)
        refused = [(px, py) for px, py in zip(x, y) if joint_target(px, py) is None]
        self.assertEqual(
            len(refused),
            0,
            (
                f"valeurs par défaut de drawer : {len(refused)} point(s) sur {len(x)} "
                f"hors d'atteinte (centre ({DEFAULTS['center_x']}, {DEFAULTS['center_y']}) m, "
                f"rayon {DEFAULTS['radius']} m), "
                f"par exemple ({refused[0][0]:.4f}, {refused[0][1]:.4f}) m"
                if refused
                else ""
            ),
        )
