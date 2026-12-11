"""Test de pen_controller : vitesse et accélération des moteurs limitées.

Quand la cible du stylo saute loin, pen_controller ne doit pas envoyer d'un coup les angles
de la nouvelle cible : il doit y aller en LISSANT le mouvement, sans dépasser la vitesse ni
l'accélération maximales des moteurs. Limiter n'est pas refuser : la cible doit être atteinte.

Contrat vérifié (paramètres ROS de pen_controller, fixés par ce test) :
  * command_rate_hz          (Hz)     : pen_controller publie ses commandes à cette cadence,
                                        de période T = 1 / command_rate_hz, pendant qu'il
                                        rejoint la cible ;
  * limits.max_velocity      (rad/s)  : entre deux commandes successives, chaque moteur
                                        bouge d'au plus max_velocity * T ;
  * limits.max_acceleration  (rad/s²) : d'une commande à la suivante, le pas d'un moteur
                                        change d'au plus max_acceleration * T², départ et
                                        arrêt compris (le robot part du repos et s'arrête
                                        sur la cible).
Le test ne mesure pas de vitesse avec l'horloge (l'heure d'arrivée des messages varie de
quelques ms) : il vérifie la suite des commandes, ce qui le rend déterministe.

Valeurs :
  * vitesse max 6.0 rad/s : celle des servos dans la simulation (FiveBarsSim.DEFAULT_MAX_SPEED,
    AX-12A à vide ≈ 59 tr/min) et dans l'URDF (<limit velocity="6.0">) ;
  * accélération max 30 rad/s² : vitesse max atteinte en 0.2 s. Aucune donnée constructeur :
    valeur prudente, à mesurer sur le vrai robot.
"""

from dataclasses import asdict
import time
import unittest

from expected_failure import expected_failure
from five_bars_kinematics import Geometry, inverse_kinematics
from five_bars_mujoco.sim import default_model_path, FiveBarsGeometry, FiveBarsSim
from geometry_msgs.msg import Point
import launch
import launch_ros.actions
import launch_testing.actions
import mujoco
import numpy as np
import pytest
import rclpy
from std_msgs.msg import Float64MultiArray

COMMAND_TOPIC = "/forward_position_controller/commands"
MAX_VELOCITY = FiveBarsSim.DEFAULT_MAX_SPEED  # rad/s
MAX_ACCELERATION = 30.0  # rad/s²
COMMAND_RATE_HZ = 100.0  # Hz
PERIOD = 1.0 / COMMAND_RATE_HZ  # s
REL_TOL = 1e-3  # marge relative sur les bornes (arrondis de calcul)
ARRIVAL_TOL = 1e-6  # rad : écart toléré entre la dernière commande et les angles de la cible
TARGET_RATE_HZ = 50.0  # cadence d'envoi des cibles, comme le nœud drawer

# Deux points atteignables, dans les débattements et sans collision entre les bras,
# éloignés l'un de l'autre : chaque moteur doit tourner d'environ 1 rad (60°).
POINT_A = (0.07345, 0.20220)  # position "home" du stylo
POINT_B = (-0.030, 0.170)

_MODEL = mujoco.MjModel.from_xml_path(default_model_path())
GEOMETRY = FiveBarsGeometry.from_model(_MODEL)
Q1_RANGE = tuple(float(v) for v in _MODEL.jnt_range[_MODEL.joint("joint_q1").id])
Q4_RANGE = tuple(float(v) for v in _MODEL.jnt_range[_MODEL.joint("joint_q4").id])


def joint_target(point):
    """Angles (q1, q4) que pen_controller doit finir par commander pour ce point."""
    q = inverse_kinematics(point[0], point[1], Geometry(**asdict(GEOMETRY)))
    return None if q is None else np.array(q)


def pen_controller_parameters():
    """Géométrie et débattements lus dans le modèle MuJoCo, plus le contrat de mouvement."""
    params = {
        f"geometry.{k}": float(getattr(GEOMETRY, k))
        for k in ("l0", "l1", "l2", "l3", "l4", "pen_dx", "pen_dy")
    }
    params.update(
        {
            "limits.q1_min": Q1_RANGE[0],
            "limits.q1_max": Q1_RANGE[1],
            "limits.q4_min": Q4_RANGE[0],
            "limits.q4_max": Q4_RANGE[1],
            "limits.max_velocity": MAX_VELOCITY,
            "limits.max_acceleration": MAX_ACCELERATION,
            "command_rate_hz": COMMAND_RATE_HZ,
        }
    )
    return params


@pytest.mark.launch_test
def generate_test_description():
    pen_controller = launch_ros.actions.Node(
        package="five_bars_control",
        executable="pen_controller",
        parameters=[pen_controller_parameters()],
    )
    return launch.LaunchDescription([pen_controller, launch_testing.actions.ReadyToTest()])


def worst_violation(values, bound):
    """Renvoie (indice, joint, valeur) du plus grand |value| au-delà de bound, ou None."""
    over = np.abs(values) - bound * (1.0 + REL_TOL)
    k, j = np.unravel_index(np.argmax(over), over.shape)
    return None if over[k, j] <= 0.0 else (int(k), ("q1", "q4")[j], float(values[k, j]))


class TestPenControllerMotionLimits(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.q_a = joint_target(POINT_A)
        cls.q_b = joint_target(POINT_B)
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node("test_pen_controller_motion_limits")
        self.commands = []  # (heure de réception, np.array([q1, q4]))
        self.node.create_subscription(
            Float64MultiArray,
            COMMAND_TOPIC,
            lambda msg: self.commands.append((time.monotonic(), np.array(msg.data))),
            100,
        )
        self.target_pub = self.node.create_publisher(Point, "/pen_target", 10)
        end = time.time() + 10.0
        while time.time() < end and (
            self.target_pub.get_subscription_count() == 0
            or self.node.count_publishers(COMMAND_TOPIC) == 0
        ):
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.assertGreater(
            self.target_pub.get_subscription_count(),
            0,
            "pen_controller ne s'est pas abonné à /pen_target",
        )
        self.assertGreater(
            self.node.count_publishers(COMMAND_TOPIC),
            0,
            f"pen_controller ne publie pas sur {COMMAND_TOPIC}",
        )
        # Chaque test part du robot immobile au point A.
        self.assertTrue(self.go_to(POINT_A, self.q_a), "le robot n'a pas rejoint le point A")

    def tearDown(self):
        self.node.destroy_node()

    # ------------------------------------------------------------------ outils
    def publish_for(self, point, duration):
        """Envoie la cible `point` à TARGET_RATE_HZ pendant `duration` s."""
        end = time.time() + duration
        while time.time() < end:
            self.target_pub.publish(Point(x=point[0], y=point[1], z=0.0))
            tick = time.time() + 1.0 / TARGET_RATE_HZ
            while time.time() < tick:
                rclpy.spin_once(self.node, timeout_sec=0.005)

    def go_to(self, point, q_goal, timeout=5.0):
        """Envoie la cible jusqu'à ce que la dernière commande soit q_goal.

        Laisse ensuite le temps aux derniers messages d'arriver. Renvoie True si la cible
        est atteinte.
        """
        end = time.time() + timeout
        while time.time() < end:
            self.publish_for(point, 0.1)
            if self.commands and np.allclose(self.commands[-1][1], q_goal, atol=ARRIVAL_TOL):
                self.publish_for(point, 0.3)
                return True
        return False

    def record(self, *segments):
        """Envoie une suite de cibles [(point, durée), ...] ; renvoie les commandes reçues."""
        self.commands.clear()
        for point, duration in segments:
            self.publish_for(point, duration)
        return list(self.commands)

    def assert_moved(self, commands):
        self.assertGreater(len(commands), 0, "aucune commande reçue : rien à vérifier")
        moved = max(np.max(np.abs(q - self.q_a)) for _, q in commands)
        self.assertGreater(moved, 0.1, "le robot n'a pas bougé : rien à vérifier")

    def assert_acceleration_limited(self, commands, q_final, situation):
        """Vérifie le pas des moteurs, du repos en A jusqu'à l'arrêt en q_final."""
        self.assert_moved(commands)
        self.assertTrue(
            np.allclose(commands[-1][1], q_final, atol=ARRIVAL_TOL),
            f"{situation} : cible pas atteinte, impossible de vérifier l'arrêt",
        )
        # Robot immobile avant (deux fois A) et après (la dernière commande est maintenue).
        q = np.array([self.q_a, self.q_a] + [c for _, c in commands] + [q_final])
        step_changes = np.diff(q, n=2, axis=0)
        bound = MAX_ACCELERATION * PERIOD**2
        bad = worst_violation(step_changes, bound)
        if bad:
            self.fail(
                f"{situation} : le pas de {bad[1]} change de {bad[2]:+.4f} rad entre deux "
                f"commandes (n° {bad[0]}), soit {abs(bad[2]) / PERIOD**2:.0f} rad/s² à "
                f"{COMMAND_RATE_HZ:.0f} Hz > {MAX_ACCELERATION:.0f} rad/s² "
                f"(borne {bound:.4f} rad par pas)"
            )

    # ------------------------------------------------------------------- tests
    def test_scenario_is_meaningful(self):
        # Sans grand saut entre A et B, les tests suivants ne vérifieraient rien.
        for name, q in (("A", self.q_a), ("B", self.q_b)):
            self.assertIsNotNone(q, f"point {name} inatteignable par le modèle inverse")
            self.assertTrue(
                Q1_RANGE[0] <= q[0] <= Q1_RANGE[1] and Q4_RANGE[0] <= q[1] <= Q4_RANGE[1],
                f"point {name} hors débattements",
            )
        self.assertGreater(
            np.min(np.abs(self.q_b - self.q_a)),
            0.5,
            "A et B trop proches : chaque moteur doit tourner d'au moins 0.5 rad",
        )

    def test_far_target_is_reached(self):
        # Limiter n'est pas refuser : la cible lointaine doit finir par être atteinte.
        self.assertTrue(
            self.go_to(POINT_B, self.q_b),
            f"aucune commande n'a amené le robot en B {tuple(self.q_b)} en 5 s",
        )

    @expected_failure("pen_controller ne limite pas encore la vitesse (fonction à coder)")
    def test_velocity_is_limited(self):
        commands = self.record((POINT_B, 3.0))
        self.assert_moved(commands)
        q = np.array([self.q_a] + [c for _, c in commands])
        bound = MAX_VELOCITY * PERIOD
        bad = worst_violation(np.diff(q, axis=0), bound)
        if bad:
            self.fail(
                f"{bad[1]} bouge de {bad[2]:+.4f} rad entre deux commandes (n° {bad[0]}), "
                f"soit {abs(bad[2]) / PERIOD:.1f} rad/s à {COMMAND_RATE_HZ:.0f} Hz "
                f"> {MAX_VELOCITY:.1f} rad/s (borne {bound:.4f} rad par pas)"
            )
        # La borne par pas n'a de sens que si les commandes ne sont pas plus rapprochées
        # que la cadence annoncée (marge large : l'heure de réception varie de quelques ms).
        moving = [
            t
            for (t, c), (_, prev) in zip(commands[1:], commands[:-1])
            if np.max(np.abs(c - prev)) > 0.0
        ]
        if len(moving) >= 10:
            mean_period = (moving[-1] - moving[0]) / (len(moving) - 1)
            self.assertGreater(
                mean_period,
                0.5 * PERIOD,
                f"commandes toutes les {mean_period * 1000:.1f} ms pendant le mouvement, "
                f"plus vite que la cadence annoncée ({PERIOD * 1000:.0f} ms)",
            )

    @expected_failure("pen_controller ne limite pas encore l'accélération (fonction à coder)")
    def test_acceleration_is_limited_on_start_and_stop(self):
        commands = self.record((POINT_B, 3.0))
        self.assert_acceleration_limited(commands, self.q_b, "départ et arrêt A -> B")

    @expected_failure("pen_controller ne limite pas encore l'accélération (fonction à coder)")
    def test_acceleration_is_limited_on_direction_change(self):
        # La cible repasse de B à A alors que le robot est lancé vers B : il doit freiner
        # avant de repartir dans l'autre sens.
        commands = self.record((POINT_B, 0.15), (POINT_A, 3.0))
        self.assert_acceleration_limited(commands, self.q_a, "demi-tour A -> B -> A")
