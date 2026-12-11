"""Tests de l'URDF du robot (urdf/five_bars.urdf.xacro).

C'est l'URDF qu'utilisent robot_state_publisher et RViz, en simulation comme sur le vrai robot.

Le test génère l'URDF avec xacro (comme les launch), puis calcule lui-même la position des
repères en enchaînant les transformations des liaisons, comme le fait robot_state_publisher.
Juges :
  * config/geometry.yaml (longueurs, débattements, configuration de référence) ;
  * une construction géométrique indépendante (intersection de cercles, sommes de vecteurs)
    pour les angles passifs et la position du stylo. five_bars_kinematics n'est pas utilisé :
    il dépend déjà de ce paquet pour ses propres tests (dépendance circulaire sinon).
"""

import math
import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np
import pytest
import yaml

SHARE = get_package_share_directory("five_bars_description")
with open(os.path.join(SHARE, "config", "geometry.yaml")) as _f:
    CFG = yaml.safe_load(_f)
G, LIM, REF = CFG["geometry"], CFG["limits"], CFG["reference_configuration"]
MOTORS, PASSIVE = ("joint_q1", "joint_q4"), ("joint_A2", "joint_A4")


@pytest.fixture(scope="module")
def urdf():
    import xacro

    doc = xacro.process_file(os.path.join(SHARE, "urdf", "five_bars.urdf.xacro"))
    return ET.fromstring(doc.toxml())


def joints(urdf):
    return {j.get("name"): j for j in urdf.findall("joint")}


def floats(text):
    return [float(v) for v in text.split()]


# ------------------------------------------------------------ cinématique de l'URDF
def joint_transform(joint, q):
    """Renvoie la transformation parent -> enfant d'une liaison URDF.

    origin (xyz, rpy), puis rotation de q autour de axis.
    """
    origin = joint.find("origin")
    xyz = floats(origin.get("xyz", "0 0 0")) if origin is not None else [0.0, 0.0, 0.0]
    rpy = floats(origin.get("rpy", "0 0 0")) if origin is not None else [0.0, 0.0, 0.0]
    t = np.eye(4)
    t[:3, 3] = xyz
    t[:3, :3] = rotation(rpy)
    if joint.get("type") in ("revolute", "continuous"):
        axis = np.array(floats(joint.find("axis").get("xyz")))
        t = t @ axis_rotation(axis, q)
    return t


def rotation(rpy):
    r, p, y = rpy
    rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    return rz @ ry @ rx


def axis_rotation(axis, q):
    k = axis / np.linalg.norm(axis)
    kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    t = np.eye(4)
    t[:3, :3] = np.eye(3) + math.sin(q) * kx + (1 - math.cos(q)) * kx @ kx
    return t


def frame(urdf, link, q):
    """Position (x, y, z) du repère `link` dans base, pour les angles q = {liaison: angle}."""
    by_child = {j.find("child").get("link"): j for j in urdf.findall("joint")}
    t = np.eye(4)
    while link in by_child:
        j = by_child[link]
        t = joint_transform(j, q.get(j.get("name"), 0.0)) @ t
        link = j.find("parent").get("link")
    assert link == "base", f"la chaîne ne remonte pas jusqu'à base (arrêt sur {link})"
    return t[:3, 3]


# ------------------------------------------------------------ angles passifs (juge)
def closed_chain(q1, q4, branch):
    """Place (A2, A3, A4) dans le plan par intersection de cercles (None si impossible)."""
    a2 = np.array([G["l1"] * math.cos(q1), G["l1"] * math.sin(q1)])
    a4 = np.array([G["l0"] + G["l4"] * math.cos(q4), G["l4"] * math.sin(q4)])
    d = np.linalg.norm(a4 - a2)
    if d > G["l2"] + G["l3"] or d < abs(G["l2"] - G["l3"]):
        return None
    u = (a4 - a2) / d
    along = (G["l2"] ** 2 - G["l3"] ** 2 + d**2) / (2 * d)
    h = math.sqrt(max(G["l2"] ** 2 - along**2, 0.0))
    a3 = a2 + along * u + branch * h * np.array([-u[1], u[0]])
    return a2, a3, a4


def passive_angles(q1, q4, branch):
    """Angles relatifs joint_A2, joint_A4 qui ferment la chaîne."""
    chain = closed_chain(q1, q4, branch)
    if chain is None:
        return None
    a2, a3, a4 = chain
    theta2 = math.atan2(*(a3 - a2)[::-1])
    theta3 = math.atan2(*(a3 - a4)[::-1])
    wrap = lambda a: math.atan2(math.sin(a), math.cos(a))  # noqa: E731
    return wrap(theta2 - q1), wrap(theta3 - q4)


def home_branch():
    """Branche d'assemblage de la CAO (celle de reference_configuration)."""
    for branch in (1, -1):
        a2, _ = passive_angles(REF["q1"], REF["q4"], branch)
        if abs(a2 - REF["joint_A2"]) < 0.05:
            return branch
    raise AssertionError("reference_configuration ne correspond à aucune branche")


def pen_position(q1, q4, branch):
    """Pointe du stylo : A3 + pen_dx le long de A2->A3 + pen_dy à gauche (porté par link2)."""
    a2, a3, _ = closed_chain(q1, q4, branch)
    u = (a3 - a2) / np.linalg.norm(a3 - a2)
    return a3 + G["pen_dx"] * u + G["pen_dy"] * np.array([-u[1], u[0]])


def configurations():
    """Renvoie les (q1, q4) des débattements pour lesquels la chaîne se ferme."""
    out = []
    for q1 in np.linspace(*LIM["q1"], 7):
        for q4 in np.linspace(*LIM["q4"], 7):
            if closed_chain(q1, q4, home_branch()) is not None:
                out.append((float(q1), float(q4)))
    return out


# ------------------------------------------------------------------- tests
def test_xacro_generates_a_robot(urdf):
    assert urdf.tag == "robot"
    names = {link.get("name") for link in urdf.findall("link")}
    assert {"base", "link1", "link2", "link3", "link4", "pen_tip"} <= names


def test_joint_types_and_axes(urdf):
    js = joints(urdf)
    for name in MOTORS:
        assert js[name].get("type") == "revolute", f"{name} : moteur à débattement limité"
    for name in PASSIVE:
        assert js[name].get("type") == "continuous", f"{name} : pivot passif libre"
    for name in MOTORS + PASSIVE:
        assert floats(js[name].find("axis").get("xyz")) == [
            0.0,
            0.0,
            1.0,
        ], f"{name} : axe z0 (mécanisme plan)"


def test_motor_limits_match_geometry_yaml(urdf):
    js = joints(urdf)
    for name, key in (("joint_q1", "q1"), ("joint_q4", "q4")):
        limit = js[name].find("limit")
        assert (float(limit.get("lower")), float(limit.get("upper"))) == pytest.approx(
            tuple(LIM[key])
        ), f"débattements de {name} dans l'URDF ≠ geometry.yaml"


def test_ros2_control_drives_only_the_motors(urdf):
    rc = urdf.find("ros2_control")
    assert rc is not None, "pas de balise <ros2_control>"
    rc_joints = {j.get("name"): j for j in rc.findall("joint")}
    assert set(rc_joints) == set(MOTORS), "seuls q1 et q4 sont motorisés et mesurés"
    for name, key in (("joint_q1", "q1"), ("joint_q4", "q4")):
        j = rc_joints[name]
        assert [c.get("name") for c in j.findall("command_interface")] == ["position"]
        assert {s.get("name") for s in j.findall("state_interface")} == {
            "position",
            "velocity",
            "effort",
        }
        params = {
            p.get("name"): float(p.text) for p in j.find("command_interface").findall("param")
        }
        assert (params["min"], params["max"]) == pytest.approx(
            tuple(LIM[key])
        ), f"bornes de commande ros2_control de {name} ≠ geometry.yaml"


def test_ros2_control_starts_at_reference_configuration(urdf):
    for j in urdf.find("ros2_control").findall("joint"):
        init = next(s for s in j.findall("state_interface") if s.get("name") == "position").find(
            "param"
        )
        key = "q1" if j.get("name") == "joint_q1" else "q4"
        assert float(init.text) == pytest.approx(
            REF[key], abs=1e-6
        ), f"{j.get('name')} : position initiale ≠ home"


def test_reference_configuration_closes_the_chain(urdf):
    q = {
        "joint_q1": REF["q1"],
        "joint_q4": REF["q4"],
        "joint_A2": REF["joint_A2"],
        "joint_A4": REF["joint_A4"],
    }
    gap = np.linalg.norm(frame(urdf, "A3_link2", q)[:2] - frame(urdf, "A3_link3", q)[:2])
    assert (
        gap < 1e-3
    ), f"configuration home de geometry.yaml : A3 gauche et droit à {gap * 1e3:.3f} mm"


def test_chain_closes_over_the_workspace(urdf):
    branch = home_branch()
    configs = configurations()
    assert len(configs) > 10
    for q1, q4 in configs:
        a2, a4 = passive_angles(q1, q4, branch)
        q = {"joint_q1": q1, "joint_q4": q4, "joint_A2": a2, "joint_A4": a4}
        gap = np.linalg.norm(frame(urdf, "A3_link2", q)[:2] - frame(urdf, "A3_link3", q)[:2])
        assert (
            gap < 1e-9
        ), f"(q1, q4) = ({q1:.3f}, {q4:.3f}) : A3 gauche et droit à {gap * 1e3:.6f} mm dans l'URDF"


def test_pen_tip_is_where_the_pen_is(urdf):
    # Ce que RViz affiche (TF base -> pen_tip) doit être là où la géométrie place le stylo.
    branch = home_branch()
    for q1, q4 in configurations():
        a2, a4 = passive_angles(q1, q4, branch)
        q = {"joint_q1": q1, "joint_q4": q4, "joint_A2": a2, "joint_A4": a4}
        pen = frame(urdf, "pen_tip", q)
        expected = pen_position(q1, q4, branch)
        assert pen[:2] == pytest.approx(
            expected, abs=1e-9
        ), f"(q1, q4) = ({q1:.3f}, {q4:.3f}) : pen_tip URDF {pen[:2]} ≠ stylo attendu {expected}"
        assert pen[2] == pytest.approx(G["pen_z"]), "hauteur de la pointe ≠ pen_z"
