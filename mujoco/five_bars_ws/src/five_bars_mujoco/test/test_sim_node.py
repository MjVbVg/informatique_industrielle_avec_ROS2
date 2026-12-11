"""Tests du nœud sim_node : la simulation MuJoCo pilotée par topics ROS.

Le nœud est lancé sans fenêtre (use_viewer:=false). Le test lui envoie des commandes
[q1, q4] et lit ce qu'il publie : état des moteurs, état complet, position du stylo.
Le juge est chain_geometry.py (sommes de vecteurs à partir des longueurs) : il ne réutilise
pas FiveBarsSim, qui est le code testé.
"""

import math
import time
import unittest

from chain_geometry import as_dict, closure_gap, HOME_QPOS, pen_xy, Q1_RANGE, Q4_RANGE
from five_bars_mujoco import topics
from five_bars_mujoco.sim import FiveBarsSim
from geometry_msgs.msg import PointStamped
import launch
import launch_ros.actions
import launch_testing.actions
import numpy as np
import pytest
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger

PUBLISH_RATE = 200.0  # Hz, valeur par défaut du nœud
MAX_SPEED = FiveBarsSim.DEFAULT_MAX_SPEED  # rad/s, limitation de consigne du nœud
ANGLE_TOL = 1e-3  # rad : écart toléré entre commande et position atteinte
SETTLE_TIMEOUT = 5.0  # s
COMMAND = (2.0, 1.3)  # rad : une configuration atteignable, loin de "home"


@pytest.mark.launch_test
def generate_test_description():
    sim = launch_ros.actions.Node(
        package="five_bars_mujoco",
        executable="sim_node",
        parameters=[{"use_viewer": False, "publish_rate": PUBLISH_RATE}],
    )
    return launch.LaunchDescription([sim, launch_testing.actions.ReadyToTest()])


class TestSimNode(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node("test_sim_node")
        self.actuated, self.full, self.pen = [], [], []
        self.node.create_subscription(
            JointState, topics.SIM_ACTUATED_STATE_TOPIC, self.actuated.append, 100
        )
        self.node.create_subscription(
            JointState, topics.SIM_FULL_STATE_TOPIC, self.full.append, 100
        )
        self.node.create_subscription(PointStamped, topics.SIM_PEN_TOPIC, self.pen.append, 100)
        self.cmd_pub = self.node.create_publisher(Float64MultiArray, topics.COMMAND_TOPIC, 10)
        self.reset_client = self.node.create_client(Trigger, "/five_bars_sim/reset")
        self.assertTrue(
            self.reset_client.wait_for_service(timeout_sec=10.0),
            "service /five_bars_sim/reset introuvable : sim_node n'a pas démarré ?",
        )
        self.assertTrue(
            self.wait_until(lambda: self.actuated and self.full and self.pen, 10.0),
            "sim_node ne publie pas ses états",
        )
        self.reset()

    def tearDown(self):
        self.node.destroy_node()

    # ------------------------------------------------------------------ outils
    def spin_for(self, duration):
        end = time.time() + duration
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def wait_until(self, condition, timeout):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)
            if condition():
                return True
        return False

    def reset(self):
        future = self.reset_client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
        self.assertTrue(future.done() and future.result().success, "le reset a échoué")
        self.spin_for(0.1)
        self.clear()

    def clear(self):
        self.actuated.clear()
        self.full.clear()
        self.pen.clear()

    def send(self, *values):
        self.cmd_pub.publish(Float64MultiArray(data=[float(v) for v in values]))

    def motors(self):
        """Dernière position (q1, q4) publiée."""
        return np.array(self.actuated[-1].position)

    def settle_on(self, q_goal):
        """Envoie la commande jusqu'à ce que les moteurs y soient et s'y arrêtent."""

        def arrived():
            return (
                self.actuated
                and np.allclose(self.motors(), q_goal, atol=ANGLE_TOL)
                and np.max(np.abs(self.actuated[-1].velocity)) < 1e-2
            )

        end = time.time() + SETTLE_TIMEOUT
        while time.time() < end:
            self.send(*q_goal)
            if self.wait_until(arrived, 0.1):
                return True
        return False

    # ------------------------------------------------------------------- tests
    def test_publishes_all_states(self):
        self.spin_for(1.0)
        self.assertEqual(list(self.actuated[-1].name), ["joint_q1", "joint_q4"])
        self.assertEqual(sorted(self.full[-1].name), sorted(HOME_QPOS))
        self.assertEqual(self.pen[-1].header.frame_id, topics.BASE_FRAME)
        for msg in (self.actuated[-1], self.full[-1]):
            self.assertEqual(len(msg.position), len(msg.name))
            self.assertEqual(len(msg.velocity), len(msg.name))
        # Cadence : au moins la moitié de publish_rate (la machine de test peut être chargée).
        self.assertGreater(
            len(self.actuated),
            0.5 * PUBLISH_RATE,
            f"{len(self.actuated)} états en 1 s pour {PUBLISH_RATE:.0f} Hz annoncés",
        )

    def test_starts_at_home(self):
        self.spin_for(0.2)
        q = as_dict(self.full[-1])
        for joint, value in HOME_QPOS.items():
            self.assertAlmostEqual(q[joint], value, delta=ANGLE_TOL, msg=joint)

    def test_follows_command(self):
        self.assertTrue(
            self.settle_on(COMMAND),
            f"les moteurs n'ont pas rejoint {COMMAND} en {SETTLE_TIMEOUT} s "
            f"(dernière position {self.motors()})",
        )

    def test_full_state_closes_the_chain(self):
        for command in ((math.radians(90), math.radians(66)), COMMAND, (2.4, 0.9)):
            self.assertTrue(self.settle_on(command), f"commande {command} non atteinte")
            gap = closure_gap(as_dict(self.full[-1]))
            self.assertLess(
                gap, 1e-4, f"commande {command} : A3 gauche et droit à {gap * 1e3:.3f} mm"
            )

    def test_pen_position_matches_joint_angles(self):
        self.assertTrue(self.settle_on(COMMAND))
        self.spin_for(0.1)
        expected = pen_xy(as_dict(self.full[-1]))
        measured = np.array([self.pen[-1].point.x, self.pen[-1].point.y])
        np.testing.assert_allclose(
            measured,
            expected,
            atol=1e-6,
            err_msg="stylo publié ≠ stylo placé par la chaîne gauche",
        )

    def test_command_is_saturated_to_joint_limits(self):
        # Au-delà des débattements, les moteurs s'arrêtent en butée (q1 max, q4 min).
        limits = (Q1_RANGE[1], Q4_RANGE[0])
        end = time.time() + SETTLE_TIMEOUT
        while time.time() < end and not (
            self.actuated and np.allclose(self.motors(), limits, atol=ANGLE_TOL)
        ):
            self.send(10.0, -10.0)
            self.spin_for(0.1)
        np.testing.assert_allclose(
            self.motors(), limits, atol=ANGLE_TOL, err_msg="commande hors débattements non saturée"
        )

    def test_invalid_commands_are_ignored(self):
        before = (
            self.motors()
            if self.actuated
            else np.array([HOME_QPOS["joint_q1"], HOME_QPOS["joint_q4"]])
        )
        for bad in ((1.0,), (1.0, 2.0, 3.0), (math.nan, 1.0), (1.0, math.inf)):
            self.send(*bad)
        self.spin_for(1.0)
        np.testing.assert_allclose(
            self.motors(),
            before,
            atol=ANGLE_TOL,
            err_msg="une commande invalide a fait bouger le robot",
        )

    def test_reset_returns_home(self):
        self.assertTrue(self.settle_on(COMMAND))
        self.reset()
        self.spin_for(0.2)
        q = as_dict(self.full[-1])
        for joint, value in HOME_QPOS.items():
            self.assertAlmostEqual(q[joint], value, delta=ANGLE_TOL, msg=joint)

    def test_motor_speed_is_limited(self):
        # Saut de commande : la consigne rejoint la cible à MAX_SPEED rad/s au plus
        # (comme le "moving speed" d'un Dynamixel). Marge de 10 % pour l'asservissement.
        self.clear()
        self.assertTrue(self.settle_on(COMMAND))
        speeds = np.array([np.abs(m.velocity) for m in self.actuated])
        self.assertGreater(speeds.max(), 0.5 * MAX_SPEED, "le robot n'a presque pas bougé")
        self.assertLessEqual(
            speeds.max(),
            1.1 * MAX_SPEED,
            f"vitesse moteur {speeds.max():.2f} rad/s > {MAX_SPEED:.1f} rad/s",
        )
