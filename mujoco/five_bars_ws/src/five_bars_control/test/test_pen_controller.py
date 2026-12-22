"""Test de pen_controller : un point inatteignable ne doit envoyer aucune commande."""
import time
import unittest

from geometry_msgs.msg import Point
import launch
import launch_ros.actions
import launch_testing.actions
import pytest
import rclpy
from std_msgs.msg import Float64MultiArray


@pytest.mark.launch_test
def generate_test_description():
    # Lance le nœud à tester
    pen_controller = launch_ros.actions.Node(
        package="five_bars_control", executable="pen_controller")
    return launch.LaunchDescription([pen_controller, launch_testing.actions.ReadyToTest()])


class TestPenController(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        # Un petit nœud de test qui envoie des cibles et écoute les commandes
        self.node = rclpy.create_node("test_pen_controller")
        self.commands = []
        self.node.create_subscription(
            Float64MultiArray, "/forward_position_controller/commands", self.commands.append, 10)
        self.target_pub = self.node.create_publisher(Point, "/pen_target", 10)

    def tearDown(self):
        self.node.destroy_node()

    def test_unreachable_point_sends_no_command(self):
        # 1. Attendre que pen_controller soit abonné à /pen_target (10 s maximum)
        end = time.time() + 10.0
        while self.target_pub.get_subscription_count() == 0 and time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.assertGreater(self.target_pub.get_subscription_count(), 0,
                           "pen_controller ne s'est pas abonné à /pen_target")

        # 2. Envoyer un point à 10 m du robot pendant 2 s
        end = time.time() + 2.0
        while time.time() < end:
            self.target_pub.publish(Point(x=10.0, y=10.0, z=0.0))
            rclpy.spin_once(self.node, timeout_sec=0.1)

        # 3. Vérifier qu'aucune commande n'a été envoyée aux moteurs
        self.assertEqual(self.commands, [],
                         "une commande a été envoyée pour un point inatteignable")
