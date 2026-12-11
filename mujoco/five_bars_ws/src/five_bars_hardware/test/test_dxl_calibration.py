"""Tests de scripts/dxl_calibration.py, sans matériel.

Le SDK Dynamixel est remplacé par un FAUX BUS (FakeBus) : des moteurs simulés dont on règle
la position brute (0..1023 pas). Le faux bus enregistre aussi toutes les écritures, pour vérifier
que le script ne remet jamais le couple (moteurs toujours relâchés pendant la calibration).
Référence : five_bars_description/config/geometry.yaml et le modèle direct five_bars_kinematics.
"""

import importlib.util
import math
import os
import re
import sys
import types

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPT = os.path.join(HERE, "..", "scripts", "dxl_calibration.py")
GEOMETRY_YAML = os.path.join(HERE, "..", "..", "five_bars_description", "config", "geometry.yaml")
COMM_SUCCESS, COMM_TX_FAIL = 0, -1001


# ----------------------------------------------------------------- faux SDK Dynamixel
class FakeBus:
    """Moteurs simulés, partagés par tous les PortHandler/PacketHandler créés par le script."""

    def __init__(self, port="/dev/ttyUSB0", baud=1000000, ticks=None):
        self.port, self.baud = port, baud
        self.ticks = dict(ticks or {1: 512, 2: 512})  # id -> position brute
        self.writes = []  # (id, adresse, valeur)
        self.events = []  # ("write"/"read", id, adresse)
        self.bauds_tried = []

    def answers(self, ph):
        return ph.port == self.port and ph.baud == self.baud


def fake_sdk(bus):
    class PortHandler:
        def __init__(self, port):
            self.port, self.baud = port, None

        def openPort(self):
            return True

        def setBaudRate(self, baud):
            self.baud = baud
            bus.bauds_tried.append(baud)
            return True

        def closePort(self):
            pass

    class PacketHandler:
        def __init__(self, protocol):
            assert protocol == 1.0

        def ping(self, ph, dxl_id):
            ok = bus.answers(ph) and dxl_id in bus.ticks
            return (12 if ok else 0), (COMM_SUCCESS if ok else COMM_TX_FAIL), 0

        def read2ByteTxRx(self, ph, dxl_id, addr):
            bus.events.append(("read", dxl_id, addr))
            if not (bus.answers(ph) and dxl_id in bus.ticks):
                return 0, COMM_TX_FAIL, 0
            return int(round(bus.ticks[dxl_id])), COMM_SUCCESS, 0

        def write1ByteTxRx(self, ph, dxl_id, addr, value):
            bus.events.append(("write", dxl_id, addr))
            bus.writes.append((dxl_id, addr, value))
            return COMM_SUCCESS, 0

        def getTxRxResult(self, result):
            return f"erreur de communication {result}"

        def getRxPacketError(self, error):
            return f"erreur moteur {error}"

    module = types.ModuleType("dynamixel_sdk")
    module.COMM_SUCCESS, module.PortHandler, module.PacketHandler = (
        COMM_SUCCESS,
        PortHandler,
        PacketHandler,
    )
    return module


@pytest.fixture
def bus(monkeypatch):
    bus = FakeBus()
    monkeypatch.setitem(sys.modules, "dynamixel_sdk", fake_sdk(bus))
    return bus


@pytest.fixture
def dxl(bus):
    spec = importlib.util.spec_from_file_location("dxl_calibration_under_test", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def run(dxl, monkeypatch, *argv):
    monkeypatch.setattr(sys, "argv", ["dxl_calibration.py", *argv])
    dxl.main()


def geometry_yaml():
    with open(GEOMETRY_YAML) as f:
        return yaml.safe_load(f)


# ------------------------------------------------------------------ conversions
CALIBS = [{"tick_at_90deg": 512.0, "direction": 1}, {"tick_at_90deg": 300.5, "direction": -1}]


@pytest.mark.parametrize("c", CALIBS)
def test_reference_tick_is_90_degrees(dxl, c):
    assert dxl.tick_to_deg(c["tick_at_90deg"], c) == pytest.approx(90.0)


@pytest.mark.parametrize("c", CALIBS)
def test_full_range_is_300_degrees(dxl, c):
    # AX-12A : 1023 pas = 300°, le signe suit la direction
    span = dxl.tick_to_deg(c["tick_at_90deg"] + 1023, c) - dxl.tick_to_deg(c["tick_at_90deg"], c)
    assert span == pytest.approx(300.0 * c["direction"])


@pytest.mark.parametrize("c", CALIBS)
def test_deg_to_tick_inverts_tick_to_deg(dxl, c):
    for tick in (0, 1, 100.5, 512, 1023):
        assert dxl.deg_to_tick(dxl.tick_to_deg(tick, c), c) == pytest.approx(tick)


def test_joint_limits_match_geometry_yaml(dxl):
    limits = geometry_yaml()["limits"]
    for name, script_limits in (("q1", dxl.Q1_LIMITS), ("q4", dxl.Q4_LIMITS)):
        expected = tuple(math.degrees(v) for v in limits[name])
        assert script_limits == pytest.approx(
            expected, abs=0.01
        ), f"débattements {name} du script {script_limits}° ≠ geometry.yaml {expected}°"


# ------------------------------------------------------------------ scan
def test_scan_finds_the_motors(dxl, bus, monkeypatch, capsys):
    run(dxl, monkeypatch, "scan", "--port", "/dev/ttyUSB0", "--max-id", "5")
    out = capsys.readouterr().out
    assert "ID 1 sur /dev/ttyUSB0 à 1000000 bauds" in out
    assert "ID 2 sur /dev/ttyUSB0 à 1000000 bauds" in out
    assert bus.bauds_tried == [
        1000000
    ], "après avoir trouvé les moteurs, inutile d'essayer d'autres vitesses"


def test_scan_tries_other_baud_rates(dxl, bus, monkeypatch, capsys):
    bus.baud = 57600
    run(dxl, monkeypatch, "scan", "--port", "/dev/ttyUSB0", "--max-id", "3")
    assert "ID 1 sur /dev/ttyUSB0 à 57600 bauds" in capsys.readouterr().out
    assert bus.bauds_tried == [1000000, 57600]


def test_scan_without_adapter_explains(dxl, monkeypatch):
    monkeypatch.setattr(dxl.glob, "glob", lambda pattern: [])
    with pytest.raises(SystemExit, match="Aucun port série"):
        run(dxl, monkeypatch, "scan")


def test_scan_without_motors_explains(dxl, bus, monkeypatch):
    bus.ticks = {}
    with pytest.raises(SystemExit, match="Aucun moteur trouvé"):
        run(
            dxl,
            monkeypatch,
            "scan",
            "--port",
            "/dev/ttyUSB0",
            "--baud",
            "1000000",
            "--max-id",
            "3",
        )


# ------------------------------------------------------------------ calib
def calibrate(dxl, bus, monkeypatch, tmp_path, moves):
    """Lance `calib`. moves : positions brutes {id: pas} à mettre à chaque question (input)."""
    moves = list(moves)

    def answer(prompt=""):
        bus.ticks.update(moves.pop(0))
        return ""

    monkeypatch.setattr("builtins.input", answer)
    out_file = tmp_path / "calib.yaml"
    run(dxl, monkeypatch, "calib", "--id1", "1", "--id4", "2", "--out", str(out_file))
    assert moves == [], f"{len(moves)} question(s) attendue(s) non posée(s)"
    return out_file


VERTICAL = {1: 512, 2: 300}
GOOD_MOVES = [
    VERTICAL,
    {1: 580},
    VERTICAL,
    {2: 240},
]  # q1 : +68 pas (direction +1), q4 : -60 pas (-1)


def test_calib_writes_a_readable_file(dxl, bus, monkeypatch, tmp_path):
    out_file = calibrate(dxl, bus, monkeypatch, tmp_path, GOOD_MOVES)
    calib = dxl.load_calib(out_file)
    assert calib["port"] == "/dev/ttyUSB0" and calib["baud"] == 1000000
    assert calib["q1"] == {"id": 1, "tick_at_90deg": 512.0, "direction": 1}
    assert calib["q4"] == {"id": 2, "tick_at_90deg": 300.0, "direction": -1}


def test_calib_asks_again_when_arm_barely_moved(dxl, bus, monkeypatch, tmp_path):
    moves = [VERTICAL, {1: 517}, {1: 580}, VERTICAL, {2: 240}]  # 5 pas : trop peu, il redemande
    calib = dxl.load_calib(calibrate(dxl, bus, monkeypatch, tmp_path, moves))
    assert calib["q1"]["direction"] == 1


def test_calib_warns_when_limits_leave_motor_range(dxl, bus, monkeypatch, tmp_path, capsys):
    # Palonnier décalé : bras vertical à 900 pas, q1 = 170° tomberait au-delà de 1023 pas
    calibrate(dxl, bus, monkeypatch, tmp_path, [{1: 900, 2: 300}, {1: 960}, VERTICAL, {2: 240}])
    out = capsys.readouterr().out
    assert "ATTENTION : q1 sort de la plage du moteur" in out
    assert "ATTENTION : q4" not in out


def test_calib_keeps_motors_relaxed(dxl, bus, monkeypatch, tmp_path):
    calibrate(dxl, bus, monkeypatch, tmp_path, GOOD_MOVES)
    torque = [(i, v) for i, addr, v in bus.writes if addr == dxl.ADDR_TORQUE_ENABLE]
    assert sorted(i for i, _ in torque) == [1, 2], "le couple des deux moteurs doit être coupé"
    assert all(v == 0 for _, v in torque), f"couple activé pendant la calibration : {torque}"
    first_read = next(k for k, e in enumerate(bus.events) if e[0] == "read")
    assert {e[1] for e in bus.events[:first_read] if e[0] == "write"} == {
        1,
        2,
    }, "le couple doit être coupé AVANT de demander de bouger les bras"


# ------------------------------------------------------------------ read
def test_read_shows_angles_and_pen_with_project_geometry(dxl, bus, monkeypatch, tmp_path, capsys):
    kinematics = pytest.importorskip("five_bars_kinematics.kinematics")
    calib_file = tmp_path / "calib.yaml"
    calib_file.write_text(
        yaml.safe_dump(
            {
                "dynamixel": {
                    "port": "/dev/ttyUSB0",
                    "baud": 1000000,
                    "q1": {"id": 1, "tick_at_90deg": 512.0, "direction": 1},
                    "q4": {"id": 2, "tick_at_90deg": 300.0, "direction": -1},
                }
            }
        )
    )
    bus.ticks = {1: 512, 2: 382}  # q1 = 90°, q4 = 90° - 82 * 300/1023 ≈ 65.95°

    def stop(_):
        raise KeyboardInterrupt

    monkeypatch.setattr(dxl.time, "sleep", stop)
    run(dxl, monkeypatch, "read", "--id1", "1", "--id4", "2", "--calib", str(calib_file))
    out = capsys.readouterr().out

    q1 = 90.0
    q4 = 90.0 - 82 * 300.0 / 1023.0
    assert f"q1 {q1:6.1f}°" in out and f"q4 {q4:6.1f}°" in out
    g = geometry_yaml()["geometry"]
    geometry = kinematics.Geometry(
        *(g[k] for k in ("l0", "l1", "l2", "l3", "l4", "pen_dx", "pen_dy"))
    )
    x, y = kinematics.forward_kinematics(math.radians(q1), math.radians(q4), geometry)
    shown = re.search(r"stylo \(\s*([-\d.]+),\s*([-\d.]+)\) mm", out)
    assert shown, f"position du stylo non affichée : {out!r}"
    assert float(shown.group(1)) == pytest.approx(
        x * 1000, abs=0.1
    ), "x du stylo ≠ modèle direct + geometry.yaml"
    assert float(shown.group(2)) == pytest.approx(
        y * 1000, abs=0.1
    ), "y du stylo ≠ modèle direct + geometry.yaml"


def test_read_keeps_motors_relaxed(dxl, bus, monkeypatch):
    monkeypatch.setattr(dxl.time, "sleep", lambda _: (_ for _ in ()).throw(KeyboardInterrupt))
    run(dxl, monkeypatch, "read", "--id1", "1", "--id4", "2")
    torque = [(i, v) for i, addr, v in bus.writes if addr == dxl.ADDR_TORQUE_ENABLE]
    assert sorted(torque) == [(1, 0), (2, 0)]


def test_read_unplugged_motor_is_reported(dxl, bus, monkeypatch):
    bus.ticks = {1: 512}  # moteur q4 (ID 2) débranché
    monkeypatch.setattr(dxl.time, "sleep", lambda _: (_ for _ in ()).throw(KeyboardInterrupt))
    with pytest.raises(RuntimeError, match="moteur 2"):
        run(dxl, monkeypatch, "read", "--id1", "1", "--id4", "2")
