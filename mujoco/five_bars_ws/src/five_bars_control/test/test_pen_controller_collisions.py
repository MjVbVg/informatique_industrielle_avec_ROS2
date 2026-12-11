"""Test de pen_controller : un point atteignable mais qui met les bras en collision est refusé.

Le modèle inverse peut trouver des angles (q1, q4) dans les débattements pour un point
alors que, dans cette configuration, les bras du robot se heurtent. pen_controller ne doit
envoyer AUCUNE commande pour un tel point.

Juge (oracle) : MuJoCo. Le modèle five_bars.xml du projet n'a pas de collisions (toutes les
pièces ont contype = conaffinity = 0). Le test les active, en mémoire seulement, sur les
quatre bras (link1..link4), puis :
  1. balaie le plan avec une grille de points ;
  2. garde ceux que le modèle inverse atteint dans les débattements (les seuls que
     pen_controller pourrait accepter) ;
  3. place le robot MuJoCo dans la configuration correspondante et demande à MuJoCo
     s'il y a contact entre deux bras.
Les points en collision sont ensuite envoyés à pen_controller, qui doit tous les refuser.

Hypothèses du juge (à connaître pour interpréter un échec) :
  * MuJoCo approche chaque pièce par son enveloppe convexe : le contact détecté est un peu
    plus large que la pièce réelle (surtout link2, avec son porte-stylo) ;
  * link2 et link3 sont exclus l'un de l'autre : articulés ensemble en A3, leurs enveloppes
    se chevauchent toujours au niveau du pivot ;
  * le bâti et les butées ne sont pas pris en compte (seulement les bras entre eux).
"""

from dataclasses import asdict
import math
import time
import unittest

from expected_failure import expected_failure
from five_bars_kinematics import Geometry, inverse_kinematics
from five_bars_mujoco.sim import default_model_path, FiveBarsGeometry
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
ARMS = ("link1", "link2", "link3", "link4")
# Grille de recherche des points (m), pas de 4 mm. Le stylo est porté par la chaîne
# gauche : il reste à moins de l1 + |A2 -> stylo| ≈ 0.080 + 0.143 = 0.223 m de A1 (origine).
# Le carré de ±0.24 m couvre donc tout l'espace atteignable.
GRID_X = np.arange(-0.24, 0.24, 0.004)
GRID_Y = np.arange(-0.24, 0.24, 0.004)
# Temps laissé à pen_controller pour répondre à une cible (s). Il répond en quelques ms ;
# augmenter cette valeur si la machine de test est lente.
ANSWER_TIME = 0.1


class ArmCollisionOracle:
    """Modèle MuJoCo du projet, avec les collisions entre bras activées."""

    def __init__(self):
        spec = mujoco.MjSpec.from_file(default_model_path())
        # Les collisions doivent être activées AVANT la compilation : MuJoCo ne calcule
        # l'enveloppe de collision d'une pièce que si elle peut entrer en collision.
        for body in ARMS:
            for geom in spec.body(body).geoms:
                geom.contype = 1
                geom.conaffinity = 1
        spec.add_exclude(bodyname1="link2", bodyname2="link3")  # pivot A3 commun
        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        m = self.model
        self.geometry = FiveBarsGeometry.from_model(m)
        self._arm_of_body = {m.body(b).id: b for b in ARMS}
        self._qadr = {
            j: int(m.jnt_qposadr[m.joint(j).id])
            for j in ("joint_q1", "joint_A2", "joint_q4", "joint_A4")
        }
        self._pen = m.site("pen_tip").id
        self._a3_link2 = m.site("A3_link2").id
        self._a3_link3 = m.site("A3_link3").id
        self.q1_range = tuple(float(v) for v in m.jnt_range[m.joint("joint_q1").id])
        self.q4_range = tuple(float(v) for v in m.jnt_range[m.joint("joint_q4").id])

    def place(self, x, y, q1, q4):
        """Met le robot dans la configuration qui amène le stylo en (x, y) avec (q1, q4).

        Les angles des pivots passifs se déduisent du point visé : la direction A2 -> stylo
        fixe l'orientation de l'avant-bras gauche (link2), donc A3, donc celle du droit.
        Renvoie False si la configuration obtenue ne referme pas la chaîne au bon endroit.
        """
        g, m, d = self.geometry, self.model, self.data
        a2 = np.array([g.l1 * math.cos(q1), g.l1 * math.sin(q1)])
        a4 = np.array([g.l0 + g.l4 * math.cos(q4), g.l4 * math.sin(q4)])
        theta2 = math.atan2(y - a2[1], x - a2[0]) - math.atan2(g.pen_dy, g.l2 + g.pen_dx)
        a3 = a2 + g.l2 * np.array([math.cos(theta2), math.sin(theta2)])
        theta3 = math.atan2(a3[1] - a4[1], a3[0] - a4[0])
        d.qpos[:] = 0.0
        d.qpos[self._qadr["joint_q1"]] = q1
        d.qpos[self._qadr["joint_q4"]] = q4
        d.qpos[self._qadr["joint_A2"]] = theta2 - q1
        d.qpos[self._qadr["joint_A4"]] = theta3 - q4
        mujoco.mj_forward(m, d)  # cinématique + détection des contacts
        closure = np.linalg.norm(d.site_xpos[self._a3_link2] - d.site_xpos[self._a3_link3])
        pen = d.site_xpos[self._pen]
        return closure < 1e-6 and math.hypot(pen[0] - x, pen[1] - y) < 1e-6

    def colliding_pairs(self):
        """Paires de bras en contact dans la configuration courante."""
        pairs = set()
        for i in range(self.data.ncon):
            c = self.data.contact[i]
            b1 = self._arm_of_body.get(int(self.model.geom_bodyid[c.geom1]))
            b2 = self._arm_of_body.get(int(self.model.geom_bodyid[c.geom2]))
            if b1 and b2:
                pairs.add(tuple(sorted((b1, b2))))
        return sorted(pairs)

    def survey(self):
        """Balaie la grille : renvoie (points en collision, points libres).

        Seuls sont gardés les points que le modèle inverse atteint dans les débattements.
        Un point en collision est ((x, y), (q1, q4), paires de bras en contact).
        """
        geometry = Geometry(**asdict(self.geometry))
        colliding, free, misplaced = [], [], []
        for x in GRID_X:
            for y in GRID_Y:
                x, y = float(x), float(y)
                q = inverse_kinematics(x, y, geometry)
                if q is None:
                    continue
                if not (
                    self.q1_range[0] <= q[0] <= self.q1_range[1]
                    and self.q4_range[0] <= q[1] <= self.q4_range[1]
                ):
                    continue
                if not self.place(x, y, *q):
                    misplaced.append((x, y))
                    continue
                pairs = self.colliding_pairs()
                if pairs:
                    colliding.append(((x, y), q, pairs))
                else:
                    free.append((x, y))
        assert not misplaced, (
            f"{len(misplaced)} configuration(s) du modèle inverse impossibles à reproduire dans "
            f"MuJoCo (ex. {misplaced[:3]}) : le juge n'est pas fiable."
        )
        return colliding, free


ORACLE = ArmCollisionOracle()


def pen_controller_parameters():
    """Lit géométrie et débattements dans le modèle MuJoCo.

    Le nœud testé et le juge parlent ainsi forcément du même robot (même principe que les
    tests du cours).
    """
    g = ORACLE.geometry
    params = {
        f"geometry.{k}": float(getattr(g, k))
        for k in ("l0", "l1", "l2", "l3", "l4", "pen_dx", "pen_dy")
    }
    params.update(
        {
            "limits.q1_min": ORACLE.q1_range[0],
            "limits.q1_max": ORACLE.q1_range[1],
            "limits.q4_min": ORACLE.q4_range[0],
            "limits.q4_max": ORACLE.q4_range[1],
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


class TestPenControllerCollisions(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.colliding, cls.free = ORACLE.survey()
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node("test_pen_controller_collisions")
        self.commands = []
        self.node.create_subscription(Float64MultiArray, COMMAND_TOPIC, self.commands.append, 10)
        self.target_pub = self.node.create_publisher(Point, "/pen_target", 10)
        # Attendre que pen_controller soit connecté dans les deux sens (10 s maximum).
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

    def tearDown(self):
        self.node.destroy_node()

    def send(self, x, y, duration=ANSWER_TIME):
        """Envoie la cible (x, y) pendant `duration` s ; renvoie les commandes reçues."""
        self.commands.clear()
        end = time.time() + duration
        while time.time() < end:
            self.target_pub.publish(Point(x=x, y=y, z=0.0))
            rclpy.spin_once(self.node, timeout_sec=0.05)
        return list(self.commands)

    def test_survey_finds_colliding_points(self):
        # Sans point en collision, le test suivant passerait sans rien vérifier.
        self.assertGreater(
            len(self.colliding),
            0,
            "aucun point atteignable en collision trouvé : la géométrie a-t-elle changé ?",
        )

    def test_free_point_is_accepted(self):
        # Témoin : pen_controller n'a pas le droit de tout refuser.
        home = (0.07345, 0.20220)
        x, y = min(self.free, key=lambda p: math.hypot(p[0] - home[0], p[1] - home[1]))
        self.assertTrue(
            self.send(x, y, duration=2.0),
            f"aucune commande pour le point libre ({x:.3f}, {y:.3f}) m",
        )

    @expected_failure("pen_controller ne vérifie pas encore les collisions (fonction à coder)")
    def test_colliding_points_send_no_command(self):
        accepted = []
        for (x, y), (q1, q4), pairs in self.colliding:
            if self.send(x, y):
                accepted.append(
                    f"  ({x:.3f}, {y:.3f}) m -> q1={math.degrees(q1):.1f}°, "
                    f"q4={math.degrees(q4):.1f}°, contact {', '.join('-'.join(p) for p in pairs)}"
                )
        self.assertEqual(
            accepted,
            [],
            f"pen_controller a envoyé une commande pour {len(accepted)} point(s) en collision "
            f"sur {len(self.colliding)} :\n" + "\n".join(accepted),
        )
