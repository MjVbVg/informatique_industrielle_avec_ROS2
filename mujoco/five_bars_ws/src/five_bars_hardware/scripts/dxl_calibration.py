#!/usr/bin/env python3
"""dxl_calibration : trouver les moteurs Dynamixel AX-12A du robot 5 barres et les calibrer.

Les moteurs restent RELÂCHÉS (couple coupé) : on bouge les bras à la main, rien ne peut
bouger tout seul.

  scan                               trouve le port USB, la vitesse (baud) et les ID
  read  --id1 1 --id4 2 [--calib F]  affiche en continu la position brute (0..1023)
                                     et, avec F, q1/q4/stylo
  calib --id1 1 --id4 2 --out F      mesure le "zéro" et le sens de chaque moteur,
                                     écrit le fichier F

Convention de calibration (une par moteur) :
    q = 90° + direction * (pas - pas_a_90deg) * 300/1023 °
  pas_a_90deg : position brute quand le bras est VERTICAL (perpendiculaire au bâti A1A5)
  direction   : +1 si la position brute augmente quand q augmente, -1 sinon

AX-12A, protocole 1.0 : 1024 pas pour 300°, adresse 24 = couple, 36 = position actuelle.
"""
import argparse
import datetime
import glob
import math
import sys
import time

from dynamixel_sdk import COMM_SUCCESS, PacketHandler, PortHandler

PROTOCOL = 1.0
ADDR_TORQUE_ENABLE = 24
ADDR_PRESENT_POSITION = 36
DEG_PER_TICK = 300.0 / 1023.0
BAUDS = [1000000, 57600, 115200, 500000, 9600]

# Débattements de geometry.yaml (en degrés), pour vérifier la calibration
Q1_LIMITS = (30.0, 170.0)
Q4_LIMITS = (10.0, 150.0)


# --------------------------------------------------------------------------- bus
def open_bus(port, baud):
    ph = PortHandler(port)
    if not ph.openPort():
        sys.exit(f"Impossible d'ouvrir {port} : adaptateur branché ? "
                 "(ls /dev/ttyUSB* /dev/ttyACM*)")
    if not ph.setBaudRate(baud):
        sys.exit(f"Impossible de régler {port} à {baud} bauds")
    return ph, PacketHandler(PROTOCOL)


def read_tick(ph, pk, dxl_id):
    value, result, error = pk.read2ByteTxRx(ph, dxl_id, ADDR_PRESENT_POSITION)
    if result != COMM_SUCCESS:
        raise RuntimeError(f"moteur {dxl_id} : {pk.getTxRxResult(result)}")
    if error:
        raise RuntimeError(f"moteur {dxl_id} : {pk.getRxPacketError(error)}")
    return value


def read_mean(ph, pk, dxl_id, n=10):
    """Moyenne de n lectures, pour lisser le bruit."""
    return sum(read_tick(ph, pk, dxl_id) for _ in range(n)) / n


def torque_off(ph, pk, ids):
    for dxl_id in ids:
        pk.write1ByteTxRx(ph, dxl_id, ADDR_TORQUE_ENABLE, 0)


def tick_to_deg(tick, c):
    return 90.0 + c["direction"] * (tick - c["tick_at_90deg"]) * DEG_PER_TICK


def deg_to_tick(q_deg, c):
    return c["tick_at_90deg"] + c["direction"] * (q_deg - 90.0) / DEG_PER_TICK


# --------------------------------------------------------------------------- scan
def cmd_scan(args):
    found_ports = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
    ports = [args.port] if args.port else found_ports
    if not ports:
        sys.exit("Aucun port série trouvé (/dev/ttyUSB*, /dev/ttyACM*). Adaptateur branché ? "
                 "Dans Docker : lancer le conteneur avec --device /dev/ttyUSB0.")
    bauds = [args.baud] if args.baud else BAUDS
    found = []
    for port in ports:
        for baud in bauds:
            print(f"{port} à {baud} bauds : ID 0 à {args.max_id} ...", flush=True)
            ph, pk = open_bus(port, baud)
            for dxl_id in range(args.max_id + 1):
                model, result, error = pk.ping(ph, dxl_id)
                if result == COMM_SUCCESS:
                    name = "AX-12A" if model == 12 else f"modèle {model}"
                    print(f"   trouvé : ID {dxl_id} ({name})")
                    found.append((port, baud, dxl_id))
            ph.closePort()
            if any(f[0] == port and f[1] == baud for f in found):
                break  # inutile d'essayer les autres vitesses sur ce port
    if not found:
        sys.exit("Aucun moteur trouvé. Alimentation des moteurs allumée ? Bon câble ?")
    print("\nÀ retenir :", ", ".join(f"ID {i} sur {p} à {b} bauds" for p, b, i in found))


# --------------------------------------------------------------------------- read
def load_calib(path):
    import yaml
    with open(path) as f:
        return yaml.safe_load(f)["dynamixel"]


def cmd_read(args):
    ph, pk = open_bus(args.port, args.baud)
    torque_off(ph, pk, [args.id1, args.id4])
    calib = load_calib(args.calib) if args.calib else None
    fk = geometry = None
    if calib:
        try:  # position du stylo avec le modèle direct du projet (si le workspace est sourcé)
            from five_bars_kinematics.kinematics import Geometry, forward_kinematics as fk
            geometry = Geometry(0.13798, 0.080, 0.157, 0.147, 0.079, -0.016, 0.021)
        except ImportError:
            fk = None
    print("Moteurs relâchés : bouge les bras à la main. Ctrl+C pour quitter.")
    try:
        while True:
            t1, t4 = read_tick(ph, pk, args.id1), read_tick(ph, pk, args.id4)
            line = f"brut : q1 {t1:4d}  q4 {t4:4d}"
            if calib:
                q1, q4 = tick_to_deg(t1, calib["q1"]), tick_to_deg(t4, calib["q4"])
                line += f"   |   q1 {q1:6.1f}°  q4 {q4:6.1f}°"
                if fk:
                    p = fk(math.radians(q1), math.radians(q4), geometry)
                    if p:
                        line += f"   stylo ({p[0]*1000:5.1f}, {p[1]*1000:5.1f}) mm"
                    else:
                        line += "   stylo : --"
            print("\r" + line + "   ", end="", flush=True)
            time.sleep(0.1)
    except KeyboardInterrupt:
        print()
    finally:
        ph.closePort()


# --------------------------------------------------------------------------- calib
def wait_enter(msg):
    input(f"\n{msg}\n  -> appuie sur Entrée quand c'est fait ")


def measure_direction(ph, pk, dxl_id, tick_90, bras):
    while True:
        wait_enter(f"Incline le bras {bras} d'environ 20° vers la GAUCHE "
                   "(vu de dessus, stylo loin de toi : sens inverse des aiguilles d'une montre).")
        delta = read_mean(ph, pk, dxl_id) - tick_90
        if abs(delta) >= 20:  # 20 pas ≈ 6°
            return 1 if delta > 0 else -1
        print(f"  Le moteur n'a presque pas bougé ({delta:+.0f} pas). "
              "Recommence en tournant plus.")


def cmd_calib(args):
    ph, pk = open_bus(args.port, args.baud)
    ids = [args.id1, args.id4]
    torque_off(ph, pk, ids)
    for dxl_id in ids:
        read_tick(ph, pk, dxl_id)  # vérifie que les deux moteurs répondent
    print("Moteurs relâchés. Vu de dessus : moteur q1 (A1) à GAUCHE, moteur q4 (A5) à DROITE, "
          "stylo loin de toi.")

    wait_enter("1) Mets les DEUX bras moteurs VERTICAUX (perpendiculaires au bâti A1A5), "
               "avec une équerre.")
    tick1_90, tick4_90 = read_mean(ph, pk, args.id1), read_mean(ph, pk, args.id4)
    print(f"  bras verticaux : q1 = {tick1_90:.1f} pas, q4 = {tick4_90:.1f} pas")

    dir1 = measure_direction(ph, pk, args.id1, tick1_90, "GAUCHE (q1)")
    wait_enter("Remets les deux bras verticaux.")
    dir4 = measure_direction(ph, pk, args.id4, tick4_90, "DROIT (q4)")
    ph.closePort()

    calib = {
        "port": args.port, "baud": args.baud,
        "q1": {"id": args.id1, "tick_at_90deg": round(tick1_90, 1), "direction": dir1},
        "q4": {"id": args.id4, "tick_at_90deg": round(tick4_90, 1), "direction": dir4},
    }

    # Les débattements doivent tenir dans la plage du moteur (0..1023 pas = 300°)
    ok = True
    for name, lim in (("q1", Q1_LIMITS), ("q4", Q4_LIMITS)):
        ticks = sorted(deg_to_tick(q, calib[name]) for q in lim)
        print(f"  {name} de {lim[0]:.0f}° à {lim[1]:.0f}°  ->  "
              f"{ticks[0]:.0f} à {ticks[1]:.0f} pas")
        if ticks[0] < 0 or ticks[1] > 1023:
            ok = False
            print(f"  ATTENTION : {name} sort de la plage du moteur (0..1023). "
                  "Le palonnier est sûrement monté décalé : préviens le groupe avant de piloter.")

    text = (f"# Calibration Dynamixel du robot 5 barres, générée par dxl_calibration.py le "
            f"{datetime.date.today()}.\n"
            "# q = 90° + direction * (pas - tick_at_90deg) * 300/1023 °\n"
            "dynamixel:\n"
            f"  port: {calib['port']}\n"
            f"  baud: {calib['baud']}\n")
    for name in ("q1", "q4"):
        c = calib[name]
        text += (f"  {name}:\n    id: {c['id']}\n    tick_at_90deg: {c['tick_at_90deg']}\n"
                 f"    direction: {c['direction']}\n")
    with open(args.out, "w") as f:
        f.write(text)
    warning = "" if ok else " (avec des avertissements, voir plus haut)"
    print(f"\nCalibration écrite dans {args.out}" + warning)
    print("Vérifie-la avec : read --id1 ... --id4 ... --calib " + args.out)


# --------------------------------------------------------------------------- main
def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="cmd", required=True)

    s = sub.add_parser("scan", help="trouver les moteurs")
    s.add_argument("--port", help="ex. /dev/ttyUSB0 (défaut : tous les ports trouvés)")
    s.add_argument("--baud", type=int, help="une seule vitesse (défaut : les plus courantes)")
    s.add_argument("--max-id", type=int, default=20,
                   help="plus grand ID testé (défaut 20, max 252)")

    for name in ("read", "calib"):
        p = sub.add_parser(name)
        p.add_argument("--port", default="/dev/ttyUSB0")
        p.add_argument("--baud", type=int, default=1000000)
        p.add_argument("--id1", type=int, required=True, help="ID du moteur q1 (A1, à gauche)")
        p.add_argument("--id4", type=int, required=True, help="ID du moteur q4 (A5, à droite)")
    sub.choices["read"].add_argument(
        "--calib", help="fichier de calibration, pour afficher q1, q4, stylo")
    sub.choices["calib"].add_argument("--out", default="dynamixel_calibration.yaml")

    args = parser.parse_args()
    {"scan": cmd_scan, "read": cmd_read, "calib": cmd_calib}[args.cmd](args)


if __name__ == "__main__":
    main()
