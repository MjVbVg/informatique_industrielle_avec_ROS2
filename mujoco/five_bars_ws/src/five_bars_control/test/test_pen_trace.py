"""Tests du nœud pen_trace : le tracé du stylo affiché dans RViz.

pen_trace lit la TF base -> pen_tip et publie sur /five_bars/pen_trace une ligne
(visualization_msgs/Marker LINE_STRIP) qui relie les positions successives du stylo.
Le test remplace le robot : il publie lui-même la TF base -> pen_tip et /pen_down.
pen_trace est lancé avec max_points = 30 pour tester la limite sans attendre trop longtemps.

Règle de write.launch.py : « pen_trace ne trace que quand le stylo est baissé » (/pen_down).
"""

import time
import unittest

from expected_failure import expected_failure
from geometry_msgs.msg import TransformStamped
import launch
import launch_ros.actions
import launch_testing.actions
import pytest
import rclpy
from std_msgs.msg import Bool
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker

MAX_POINTS = 30
HOLD = 0.15  # s par position : pen_trace lit la TF toutes les 50 ms
PEN_Z = 0.048  # m, hauteur de la pointe dans le modèle
LIFT = 0.02  # m, pen_trace dessine 2 cm au-dessus du stylo
MIN_MOVE = 0.0005  # m, en dessous pen_trace n'ajoute pas de point


@pytest.mark.launch_test
def generate_test_description():
    pen_trace = launch_ros.actions.Node(
        package="five_bars_control",
        executable="pen_trace",
        parameters=[{"max_points": MAX_POINTS}],
    )
    return launch.LaunchDescription([pen_trace, launch_testing.actions.ReadyToTest()])


class TestPenTrace(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("test_pen_trace")
        cls.markers = []
        cls.node.create_subscription(Marker, "/five_bars/pen_trace", cls.markers.append, 10)
        cls.tf = TransformBroadcaster(cls.node)
        cls.pen_pub = cls.node.create_publisher(Bool, "/pen_down", 10)
        # Sans TF, rien ne doit être publié
        end = time.time() + 2.0
        while time.time() < end:
            rclpy.spin_once(cls.node, timeout_sec=0.05)
        cls.markers_without_tf = list(cls.markers)
        cls.pen = (0.06, 0.17)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def hold(self, x, y, duration=HOLD, pen_down=True):
        """Le stylo reste en (x, y) pendant duration (TF publiée à 50 Hz)."""
        self.__class__.pen = (x, y)
        end = time.time() + duration
        while time.time() < end:
            t = TransformStamped()
            t.header.stamp = self.node.get_clock().now().to_msg()
            t.header.frame_id, t.child_frame_id = "base", "pen_tip"
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (
                x,
                y,
                PEN_Z,
            )
            t.transform.rotation.w = 1.0
            self.tf.sendTransform(t)
            self.pen_pub.publish(Bool(data=pen_down))
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def move(self, points, pen_down=True):
        for x, y in points:
            self.hold(x, y, pen_down=pen_down)
        self.hold(*points[-1], duration=0.3, pen_down=pen_down)  # laisse passer le dernier tracé

    def line(self, n, step):
        x0, y0 = self.pen
        return [(x0 + (k + 1) * step, y0) for k in range(n)]

    def last_points(self):
        self.assertTrue(self.markers, "aucun tracé publié")
        return [(p.x, p.y) for p in self.markers[-1].points]

    # ------------------------------------------------------------------- tests
    def test_nothing_published_without_tf(self):
        self.assertEqual(self.markers_without_tf, [], "tracé publié alors qu'aucune TF n'existe")

    def test_marker_format(self):
        self.move(self.line(3, 0.002))
        m = self.markers[-1]
        self.assertEqual(m.header.frame_id, "base")
        self.assertEqual((m.ns, m.id), ("pen_trace", 0))
        self.assertEqual(m.type, Marker.LINE_STRIP)
        self.assertEqual(m.action, Marker.ADD)
        self.assertEqual(
            (m.color.r, m.color.g, m.color.b, m.color.a), (1.0, 0.0, 1.0, 1.0), "magenta opaque"
        )
        self.assertGreater(m.scale.x, 0.0, "trait d'épaisseur nulle : invisible dans RViz")

    def test_trace_follows_the_pen(self):
        points = self.line(5, 0.002)
        self.move(points)
        traced = self.last_points()[-len(points):]
        for (x, y), (tx, ty) in zip(points, traced):
            self.assertAlmostEqual(tx, x, delta=1e-9)
            self.assertAlmostEqual(ty, y, delta=1e-9)
        for p in self.markers[-1].points:
            self.assertAlmostEqual(
                p.z, PEN_Z + LIFT, delta=1e-9, msg="tracé 2 cm au-dessus du stylo"
            )

    def test_tiny_moves_are_not_added(self):
        self.move(self.line(1, 0.002))
        before = self.last_points()
        self.move(self.line(1, 0.4 * MIN_MOVE))
        self.assertEqual(self.last_points(), before, "un déplacement de 0,2 mm a ajouté un point")

    def test_trace_keeps_only_last_points(self):
        points = self.line(MAX_POINTS + 10, 0.001)
        self.move(points)
        traced = self.last_points()
        self.assertEqual(
            len(traced), MAX_POINTS, f"{len(traced)} points gardés pour max_points = {MAX_POINTS}"
        )
        self.assertAlmostEqual(
            traced[-1][0], points[-1][0], delta=1e-9, msg="le point le plus récent doit être gardé"
        )
        self.assertAlmostEqual(
            traced[0][0],
            points[-MAX_POINTS][0],
            delta=1e-9,
            msg="ce sont les points les plus anciens qui doivent être effacés",
        )

    @expected_failure("pen_trace n'écoute pas encore /pen_down (à corriger)")
    def test_pen_up_moves_are_not_traced(self):
        self.move(self.line(1, 0.002), pen_down=True)
        before = self.last_points()
        x0, y0 = self.pen
        self.move([(x0, y0 + 0.002 * (k + 1)) for k in range(5)], pen_down=False)
        after = self.last_points()
        added = [p for p in after if p not in before]
        self.assertEqual(
            added,
            [],
            f"{len(added)} point(s) tracé(s) stylo LEVÉ (/pen_down = false), "
            "or write.launch.py annonce que pen_trace ne trace que stylo baissé",
        )
