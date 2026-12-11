"""Tests de pen_controller : les angles envoyés aux moteurs.

Deux pen_controller sont lancés, qui écoutent le même /pen_target :
  * l'un avec les paramètres de geometry.yaml (comme dans draw.launch.py / write.launch.py),
    il publie sur /test/commands_yaml ;
  * l'autre SANS paramètres (valeurs par défaut écrites dans pen_controller.cpp),
    il publie sur /test/commands_default.
Juge : project_config.joint_target (modèle inverse Python + débattements de geometry.yaml).
"""

import math
import time
import unittest

from five_bars_kinematics.kinematics import inverse_kinematics
from geometry_msgs.msg import Point
import launch
import launch_ros.actions
import launch_testing.actions
import numpy as np
from project_config import (
    DRAWER,
    GEOMETRY,
    HOME_PEN,
    INSA,
    joint_target,
    pen_controller_parameters,
    waypoints,
)
import pytest
import rclpy
from std_msgs.msg import Float64MultiArray

YAML_TOPIC = "/test/commands_yaml"
DEFAULT_TOPIC = "/test/commands_default"
ANSWER_TIME = 1.0  # s : délai laissé à pen_controller pour répondre

# Points de travail réels : home, le cercle de drawer.yaml, les points d'INSA
WORK_POINTS = (
    [HOME_PEN]
    + [
        (
            DRAWER["center_x"] + DRAWER["radius"] * math.cos(a),
            DRAWER["center_y"] + DRAWER["radius"] * math.sin(a),
        )
        for a in np.linspace(0.0, 2.0 * math.pi, 8, endpoint=False)
    ]
    + [(x / 1000.0, y / 1000.0) for (x, y), _ in waypoints(INSA["points"])]
)


def outside_limits_point():
    """Un point que le modèle inverse atteint, mais avec des angles hors débattements."""
    for x in np.arange(-0.25, 0.25, 0.005):
        for y in np.arange(-0.25, 0.25, 0.005):
            if inverse_kinematics(x, y, GEOMETRY) is not None and joint_target(x, y) is None:
                return float(x), float(y)
    return None


@pytest.mark.launch_test
def generate_test_description():
    with_yaml = launch_ros.actions.Node(
        package="five_bars_control",
        executable="pen_controller",
        name="pen_controller_yaml",
        parameters=[dict(pen_controller_parameters(), command_topic=YAML_TOPIC)],
    )
    with_defaults = launch_ros.actions.Node(
        package="five_bars_control",
        executable="pen_controller",
        name="pen_controller_default",
        parameters=[{"command_topic": DEFAULT_TOPIC}],
    )
    return launch.LaunchDescription(
        [with_yaml, with_defaults, launch_testing.actions.ReadyToTest()]
    )


class TestPenControllerCommands(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("test_pen_controller_commands")
        cls.received = {YAML_TOPIC: [], DEFAULT_TOPIC: []}
        for topic, store in cls.received.items():
            cls.node.create_subscription(Float64MultiArray, topic, store.append, 10)
        cls.target_pub = cls.node.create_publisher(Point, "/pen_target", 10)
        end = time.time() + 10.0
        while cls.target_pub.get_subscription_count() < 2 and time.time() < end:
            rclpy.spin_once(cls.node, timeout_sec=0.1)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def send(self, x, y, topic=YAML_TOPIC):
        """Envoie (x, y) ; renvoie la commande reçue sur topic (data), ou None."""
        # Laisser arriver les réponses à la cible précédente, puis les oublier
        end = time.time() + 0.3
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        for store in self.received.values():
            store.clear()
        end = time.time() + ANSWER_TIME
        while time.time() < end:
            self.target_pub.publish(Point(x=float(x), y=float(y), z=0.0))
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if self.received[topic]:
                return list(self.received[topic][-1].data)
        return None

    # ------------------------------------------------------------------- tests
    def test_both_controllers_listen(self):
        self.assertEqual(
            self.target_pub.get_subscription_count(),
            2,
            "les deux pen_controller ne sont pas abonnés à /pen_target",
        )

    def test_reachable_point_commands_inverse_kinematics_angles(self):
        for x, y in WORK_POINTS:
            expected = joint_target(x, y)
            self.assertIsNotNone(
                expected, f"point de travail ({x:.4f}, {y:.4f}) m hors d'atteinte"
            )
            command = self.send(x, y)
            self.assertIsNotNone(command, f"aucune commande pour ({x:.4f}, {y:.4f}) m")
            self.assertEqual(len(command), 2, "la commande doit être [q1, q4]")
            np.testing.assert_allclose(
                command, expected, atol=1e-9, err_msg=f"angles envoyés pour ({x:.4f}, {y:.4f}) m"
            )

    def test_point_outside_joint_limits_sends_no_command(self):
        point = outside_limits_point()
        self.assertIsNotNone(point, "aucun point atteignable hors débattements trouvé")
        q = inverse_kinematics(*point, GEOMETRY)
        command = self.send(*point)
        self.assertIsNone(
            command,
            f"commande {command} pour ({point[0]:.3f}, {point[1]:.3f}) m : "
            f"q1={math.degrees(q[0]):.1f}°, q4={math.degrees(q[1]):.1f}° sont hors débattements",
        )

    def test_default_parameters_match_geometry_yaml(self):
        # Lancé sans paramètres (ros2 run), pen_controller doit se comporter
        # comme avec geometry.yaml.
        for x, y in WORK_POINTS:
            command = self.send(x, y, topic=DEFAULT_TOPIC)
            self.assertIsNotNone(
                command, f"valeurs par défaut : aucune commande pour ({x:.4f}, {y:.4f}) m"
            )
            np.testing.assert_allclose(
                command,
                joint_target(x, y),
                atol=1e-6,
                err_msg="valeurs par défaut de pen_controller ≠ geometry.yaml",
            )
