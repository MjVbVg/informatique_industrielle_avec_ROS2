"""Tests du nœud state_updater : état complet d'une chaîne fermée à partir de (q1, q4).

Seuls q1 et q4 sont mesurés (moteurs). state_updater calcule les angles des pivots passifs
(joint_A2, joint_A4) et leurs vitesses, puis publie l'état complet sur /joint_states, dont
robot_state_publisher a besoin pour RViz. Il sert aussi bien en simulation qu'avec le vrai
robot : c'est lui qui fera apparaître le robot réel dans RViz.

Le test publie de faux états moteurs, comme le ferait ros2_control, et vérifie la sortie.
Juge : chain_geometry.py (sommes de vecteurs), indépendant de FiveBarsSim.
"""

import math
import time
import unittest

from builtin_interfaces.msg import Time
from chain_geometry import as_dict, closure_gap, HOME_QPOS, pen_xy
from five_bars_mujoco import topics
from geometry_msgs.msg import PointStamped
import launch
import launch_ros.actions
import launch_testing.actions
import numpy as np
import pytest
import rclpy
from sensor_msgs.msg import JointState

# (q1, q4) en rad : départ, puis des configurations atteignables proches les unes des autres
# (le nœud part de la solution précédente pour rester sur la même branche d'assemblage).
CONFIGS = [
    (HOME_QPOS["joint_q1"], HOME_QPOS["joint_q4"]),
    (1.8, 1.2),
    (2.0, 1.3),
    (2.2, 1.0),
    (1.6, 0.9),
]
ANSWER_TIMEOUT = 2.0  # s


@pytest.mark.launch_test
def generate_test_description():
    updater = launch_ros.actions.Node(package="five_bars_mujoco", executable="state_updater")
    return launch.LaunchDescription([updater, launch_testing.actions.ReadyToTest()])


class TestStateUpdater(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node("test_state_updater")
        self.outputs, self.pens = [], []
        self.node.create_subscription(
            JointState, topics.FULL_JOINT_STATES_TOPIC, self.outputs.append, 10
        )
        self.node.create_subscription(PointStamped, topics.PEN_TOPIC, self.pens.append, 10)
        self.input_pub = self.node.create_publisher(JointState, topics.JSB_STATE_TOPIC, 10)
        end = time.time() + 10.0
        while time.time() < end and (
            self.input_pub.get_subscription_count() == 0
            or self.node.count_publishers(topics.FULL_JOINT_STATES_TOPIC) == 0
        ):
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.assertGreater(
            self.input_pub.get_subscription_count(),
            0,
            f"state_updater ne s'est pas abonné à {topics.JSB_STATE_TOPIC}",
        )
        # Chaque test part de la configuration de départ.
        self.assertIsNotNone(self.update(*CONFIGS[0]), "pas de réponse pour la configuration home")

    def tearDown(self):
        self.node.destroy_node()

    # ------------------------------------------------------------------ outils
    def publish(self, q1, q4, dq1=0.0, dq4=0.0, names=("joint_q1", "joint_q4"), stamp=None):
        msg = JointState(name=list(names), position=[q1, q4], velocity=[dq1, dq4])
        if stamp is not None:
            msg.header.stamp = stamp
        self.input_pub.publish(msg)

    def update(self, q1, q4, dq1=0.0, dq4=0.0, **kwargs):
        """Publie un état moteur ; renvoie la sortie /joint_states correspondante, ou None."""
        self.outputs.clear()
        self.pens.clear()
        end = time.time() + ANSWER_TIMEOUT
        while time.time() < end:
            self.publish(q1, q4, dq1, dq4, **kwargs)
            stop = time.time() + 0.05
            while time.time() < stop:
                rclpy.spin_once(self.node, timeout_sec=0.01)
            matching = [
                m
                for m in self.outputs
                if math.isclose(as_dict(m).get("joint_q1", math.nan), q1, abs_tol=1e-12)
                and math.isclose(as_dict(m).get("joint_q4", math.nan), q4, abs_tol=1e-12)
            ]
            if matching:
                return matching[-1]
        return None

    def silence_after(self, **kwargs):
        """Publie un état moteur pendant 1 s ; renvoie les sorties reçues (attendu : aucune)."""
        self.outputs.clear()
        end = time.time() + 1.0
        while time.time() < end:
            self.publish(**kwargs)
            rclpy.spin_once(self.node, timeout_sec=0.05)
        return list(self.outputs)

    # ------------------------------------------------------------------- tests
    def test_output_contains_all_joints(self):
        out = self.update(*CONFIGS[1])
        self.assertIsNotNone(out, "aucune sortie sur /joint_states")
        self.assertEqual(sorted(out.name), sorted(HOME_QPOS))
        self.assertEqual(len(out.position), 4)
        self.assertEqual(len(out.velocity), 4)

    def test_passive_joints_close_the_chain(self):
        for q1, q4 in CONFIGS:
            out = self.update(q1, q4)
            self.assertIsNotNone(out, f"aucune sortie pour (q1, q4) = ({q1}, {q4})")
            gap = closure_gap(as_dict(out))
            self.assertLess(gap, 1e-8, f"({q1}, {q4}) : A3 gauche et droit à {gap * 1e3:.6f} mm")

    def test_home_passive_joints_match_cad_assembly(self):
        out = self.update(*CONFIGS[0])
        q = as_dict(out)
        for joint in ("joint_A2", "joint_A4"):
            # Les angles passifs de la keyframe sont "approximatifs" (geometry.yaml) : 1e-3 rad.
            self.assertAlmostEqual(q[joint], HOME_QPOS[joint], delta=1e-3, msg=joint)

    def test_pen_position_matches_joint_angles(self):
        for q1, q4 in CONFIGS:
            out = self.update(q1, q4)
            self.assertTrue(self.pens, f"aucune position de stylo pour ({q1}, {q4})")
            pen = self.pens[-1]
            self.assertEqual(pen.header.frame_id, topics.BASE_FRAME)
            np.testing.assert_allclose(
                [pen.point.x, pen.point.y],
                pen_xy(as_dict(out)),
                atol=1e-9,
                err_msg=f"({q1}, {q4}) : stylo publié ≠ chaîne gauche",
            )

    def test_passive_velocities_match_finite_differences(self):
        # Vitesses moteurs (dq1, dq4) : la vitesse publiée d'un pivot passif doit être la
        # dérivée de son angle, estimée en avançant les moteurs de (dq1, dq4) * h.
        q1, q4 = CONFIGS[2]
        dq1, dq4 = 0.8, -0.5  # rad/s
        h = 1e-4  # s
        before = self.update(q1, q4, dq1, dq4)
        after = self.update(q1 + dq1 * h, q4 + dq4 * h, dq1, dq4)
        self.assertIsNotNone(before)
        self.assertIsNotNone(after)
        vel = dict(zip(before.name, before.velocity))
        for joint in ("joint_A2", "joint_A4"):
            estimate = (as_dict(after)[joint] - as_dict(before)[joint]) / h
            self.assertAlmostEqual(
                vel[joint],
                estimate,
                delta=1e-3 * max(1.0, abs(estimate)),
                msg=f"{joint} : vitesse publiée {vel[joint]:.5f} rad/s, "
                f"différence finie {estimate:.5f} rad/s",
            )
        self.assertAlmostEqual(vel["joint_q1"], dq1)
        self.assertAlmostEqual(vel["joint_q4"], dq4)

    def test_unreachable_input_publishes_nothing(self):
        # Bras croisés : A2 et A4 presque confondus, la chaîne ne peut pas se fermer.
        received = self.silence_after(q1=math.radians(30), q4=math.radians(150))
        self.assertEqual(received, [], "un état complet a été publié pour une chaîne impossible")
        # Et le nœud repart normalement ensuite.
        self.assertIsNotNone(self.update(*CONFIGS[1]), "plus de réponse après l'entrée impossible")

    def test_input_without_motor_joints_is_ignored(self):
        received = self.silence_after(q1=1.8, q4=1.2, names=("autre_a", "autre_b"))
        self.assertEqual(received, [], "un état a été publié sans joint_q1 ni joint_q4 en entrée")

    def test_input_stamp_is_kept(self):
        stamp = Time(sec=1234, nanosec=5678)
        out = self.update(*CONFIGS[1], stamp=stamp)
        self.assertIsNotNone(out)
        self.assertEqual((out.header.stamp.sec, out.header.stamp.nanosec), (1234, 5678))
