"""Tests du nœud writer : le stylo suit la liste de points d'insa.yaml (écrire « INSA »).

writer est lancé avec config/insa.yaml, comme dans write.launch.py. Le test :
  1. écoute 2 s sans rien publier : writer doit attendre la simulation (/joint_states) ;
  2. publie un faux /joint_states (comme le ferait la simulation) ;
  3. enregistre /pen_target et /pen_down jusqu'à la fin de l'écriture (≈ 26 s).
Les tests analysent ensuite cet enregistrement.
"""

import math
import time
import unittest

from geometry_msgs.msg import Point
import launch
import launch_ros.actions
import launch_testing.actions
import numpy as np
from project_config import distance_to_segment, INSA, INSA_FILE, joint_target, waypoints
import pytest
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

HOME_MM = (73.45, 202.2)  # départ de writer (position "home" du stylo)
WAYPOINTS = waypoints(INSA["points"])
STEP_MM = INSA["speed"] / INSA["rate_hz"]
SAME_MM = 1e-6  # deux cibles à moins de 1e-6 mm sont le même point
SILENCE_BEFORE_START = 2.0  # s sans /joint_states
END_SILENCE = 1.5  # s sans message = écriture terminée
ZONE_X, ZONE_Y = (30.0, 110.0), (155.0, 185.0)  # mm, zone d'écriture (doc, page 8)


@pytest.mark.launch_test
def generate_test_description():
    writer = launch_ros.actions.Node(
        package="five_bars_control", executable="writer", parameters=[INSA_FILE]
    )
    return launch.LaunchDescription([writer, launch_testing.actions.ReadyToTest()])


class TestWriter(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        node = cls.node = rclpy.create_node("test_writer")
        cls.targets, cls.pens = [], []  # [(heure, x mm, y mm)], [(heure, baissé ?)]
        node.create_subscription(
            Point,
            "/pen_target",
            lambda m: cls.targets.append((time.monotonic(), m.x * 1000.0, m.y * 1000.0)),
            100,
        )
        node.create_subscription(
            Bool, "/pen_down", lambda m: cls.pens.append((time.monotonic(), m.data)), 100
        )
        js_pub = node.create_publisher(JointState, "/joint_states", 10)

        end = time.time() + 10.0
        while js_pub.get_subscription_count() == 0 and time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        cls.subscribed = js_pub.get_subscription_count() > 0

        end = time.time() + SILENCE_BEFORE_START
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        cls.before_start = list(cls.targets) + list(cls.pens)

        cls.start = time.monotonic()
        js = JointState(name=["joint_q1", "joint_q4"], position=[1.5708, 1.1505])
        end = time.time() + INSA["start_delay"] + 60.0
        while time.time() < end:
            js_pub.publish(js)
            rclpy.spin_once(node, timeout_sec=0.02)
            last = max([t for t, *_ in cls.targets] + [cls.start + INSA["start_delay"]])
            if cls.targets and time.monotonic() - last > END_SILENCE:
                break

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def path(self):
        self.assertTrue(self.targets, "writer n'a publié aucune cible")
        return [(x, y) for _, x, y in self.targets]

    def aimed_waypoint(self):
        """Pour chaque cible publiée, l'indice du point d'insa.yaml vers lequel writer allait.

        Un coin peut être publié deux fois de suite (arrondi de `d <= pas` : un pas arrive à
        1e-11 mm du coin, le suivant exactement dessus). Le point est atteint à sa DERNIÈRE copie.
        """
        path, aimed, i = self.path(), [], 0
        for k, p in enumerate(path):
            aimed.append(i)
            on_point = i < len(WAYPOINTS) and math.dist(p, WAYPOINTS[i][0]) < SAME_MM
            if on_point and (
                k + 1 == len(path) or math.dist(path[k + 1], WAYPOINTS[i][0]) >= SAME_MM
            ):
                i += 1
        return aimed

    # ------------------------------------------------------------------- tests
    def test_waits_for_simulation(self):
        self.assertTrue(self.subscribed, "writer ne s'abonne pas à /joint_states")
        self.assertEqual(self.before_start, [], "writer publie avant d'avoir reçu /joint_states")

    def test_waits_start_delay(self):
        delay = self.targets[0][0] - self.start if self.targets else math.inf
        self.assertGreaterEqual(
            delay,
            INSA["start_delay"] - 0.05,
            f"première cible {delay:.2f} s après /joint_states "
            f"(start_delay = {INSA['start_delay']} s)",
        )
        self.assertLess(
            delay, INSA["start_delay"] + 0.5, f"première cible {delay:.2f} s après /joint_states"
        )

    def test_starts_from_home(self):
        first = self.path()[0]
        self.assertLessEqual(
            math.dist(first, HOME_MM),
            STEP_MM + 1e-9,
            f"première cible {first} mm : le stylo part de home {HOME_MM} mm",
        )

    def test_visits_every_point_in_order(self):
        path, i = self.path(), 0
        for p in path:
            if i < len(WAYPOINTS) and math.dist(p, WAYPOINTS[i][0]) < SAME_MM:
                i += 1
        self.assertEqual(
            i,
            len(WAYPOINTS),
            f"point n° {i} d'insa.yaml {WAYPOINTS[min(i, len(WAYPOINTS) - 1)][0]} "
            "jamais atteint (dans l'ordre)",
        )

    def test_stays_on_the_drawn_segments(self):
        corners = [HOME_MM] + [p for p, _ in WAYPOINTS]
        for p, i in zip(self.path(), self.aimed_waypoint()):
            d = distance_to_segment(p, corners[i], corners[i + 1])
            self.assertLess(
                d, 1e-6, f"cible {p} mm à {d:.4f} mm du segment {corners[i]} -> {corners[i + 1]}"
            )

    def test_step_never_exceeds_speed(self):
        path = [HOME_MM] + self.path()
        steps = [math.dist(a, b) for a, b in zip(path, path[1:])]
        worst = int(np.argmax(steps))
        self.assertLessEqual(
            steps[worst],
            STEP_MM + 1e-9,
            f"saut de {steps[worst]:.3f} mm (cible n° {worst}) > {STEP_MM:.3f} mm "
            f"= speed / rate_hz",
        )

    def test_average_speed(self):
        t = [t for t, *_ in self.targets]
        path = self.path()
        length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
        speed = length / (t[-1] - t[0])
        self.assertAlmostEqual(
            speed,
            INSA["speed"],
            delta=0.15 * INSA["speed"],
            msg=f"vitesse moyenne du stylo {speed:.1f} mm/s au lieu de {INSA['speed']} mm/s",
        )

    def test_pen_state_sent_with_every_target(self):
        self.assertEqual(len(self.pens), len(self.targets), "un /pen_down par /pen_target attendu")
        for k, ((_, down), i) in enumerate(zip(self.pens, self.aimed_waypoint())):
            expected = WAYPOINTS[min(i, len(WAYPOINTS) - 1)][1]
            self.assertEqual(
                down,
                expected,
                f"cible n° {k} vers {WAYPOINTS[i][0]} mm : stylo "
                f"{'baissé' if down else 'levé'} au lieu de "
                f"{'baissé' if expected else 'levé'}",
            )

    def test_stops_on_last_point(self):
        path, end = self.path(), WAYPOINTS[-1][0]
        self.assertLess(
            math.dist(path[-1], end), SAME_MM, f"dernière cible {path[-1]} mm au lieu de {end} mm"
        )
        first = next(k for k, p in enumerate(path) if math.dist(p, end) < SAME_MM)
        self.assertLessEqual(
            len(path) - first,
            2,
            f"writer publie encore {len(path) - first} fois le dernier point au lieu de s'arrêter",
        )

    def test_every_target_is_reachable(self):
        refused = [p for p in self.path() if joint_target(p[0] / 1000.0, p[1] / 1000.0) is None]
        self.assertEqual(
            refused, [], f"{len(refused)} cible(s) seraient refusées par pen_controller"
        )

    def test_writing_stays_in_documented_zone(self):
        down = [p for p, (_, d) in zip(self.path(), self.pens) if d]
        self.assertTrue(down, "le stylo n'est jamais baissé")
        outside = [
            p
            for p in down
            if not (ZONE_X[0] <= p[0] <= ZONE_X[1] and ZONE_Y[0] <= p[1] <= ZONE_Y[1])
        ]
        self.assertEqual(
            outside,
            [],
            f"{len(outside)} point(s) écrit(s) hors de la zone x {ZONE_X}, y {ZONE_Y} mm",
        )
