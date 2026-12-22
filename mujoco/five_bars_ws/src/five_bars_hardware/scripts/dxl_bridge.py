#!/usr/bin/env python3
"""dxl_bridge : relie ros2_control aux vrais moteurs Dynamixel AX-12A, à la place de MuJoCo.

Il parle sur les MÊMES topics que le simulateur five_bars_mujoco/sim_node, donc le hardware
interface five_bars_hardware/MujocoTopicSystem et tout le reste (contrôleurs, pen_controller,
writer) fonctionnent sans changement :

  /five_bars/joint_commands (std_msgs/Float64MultiArray [q1, q4], rad)
        --> angle -> pas (fichier de calibration) --> Goal Position (adresse 30) des moteurs
  Present Position (adresse 36) des moteurs --> pas -> angle
        --> /five_bars/sim/actuated_joint_states (sensor_msgs/JointState : joint_q1, joint_q4)

Sécurité :
  * au démarrage, la consigne de chaque moteur = sa position actuelle, PUIS le couple est
    activé : le bras ne saute pas ;
  * vitesse des moteurs limitée par le registre Moving Speed (paramètre max_speed, rad/s) ;
  * consignes bornées aux débattements (paramètres q1_min ... q4_max, rad) ;
  * à l'arrêt (Ctrl+C), le couple est coupé : les bras redeviennent libres.

Paramètres : calibration (fichier écrit par dxl_calibration.py calib, OBLIGATOIRE),
port et baud (par défaut ceux du fichier), rate_hz, max_speed, q1_min, q1_max, q4_min, q4_max,
torque_on_start.

Convention de calibration (la même que dxl_calibration.py) :
    q = 90° + direction * (pas - tick_at_90deg) * 300/1023 °
"""
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
import yaml

COMMAND_TOPIC = "/five_bars/joint_commands"
STATE_TOPIC = "/five_bars/sim/actuated_joint_states"
JOINTS = ("joint_q1", "joint_q4")

PROTOCOL = 1.0
ADDR_TORQUE_ENABLE = 24
ADDR_GOAL_POSITION = 30
ADDR_MOVING_SPEED = 32
ADDR_PRESENT_POSITION = 36
DEG_PER_TICK = 300.0 / 1023.0
RAD_S_PER_SPEED_UNIT = 0.111 * 2.0 * math.pi / 60.0  # AX-12A : 1 unité = 0,111 tr/min


def tick_to_rad(tick, c):
    """Position brute (0..1023) -> angle q (rad), avec la calibration c d'un moteur."""
    return math.radians(90.0 + c["direction"] * (tick - c["tick_at_90deg"]) * DEG_PER_TICK)


def rad_to_tick(q, c):
    """Angle q (rad) -> position brute (0..1023), bornée à la plage du moteur."""
    tick = c["tick_at_90deg"] + c["direction"] * (math.degrees(q) - 90.0) / DEG_PER_TICK
    return int(round(min(max(tick, 0.0), 1023.0)))


def speed_units(rad_s):
    """Vitesse (rad/s) -> registre Moving Speed (1..1023). 0 voudrait dire « vitesse max »."""
    return int(min(max(round(rad_s / RAD_S_PER_SPEED_UNIT), 1), 1023))


class DxlBridge(Node):

    def __init__(self):
        super().__init__("dxl_bridge")
        calib_file = self.declare_parameter("calibration", "").value
        if not calib_file:
            raise SystemExit(
                "Paramètre 'calibration' manquant : fichier écrit par "
                "« ros2 run five_bars_hardware dxl_calibration.py calib »")
        with open(calib_file) as f:
            calib = yaml.safe_load(f)["dynamixel"]
        self.calib = (calib["q1"], calib["q4"])
        port = self.declare_parameter("port", str(calib["port"])).value
        baud = int(self.declare_parameter("baud", int(calib["baud"])).value)
        rate_hz = float(self.declare_parameter("rate_hz", 50.0).value)
        max_speed = float(self.declare_parameter("max_speed", 1.0).value)  # rad/s
        self.limits = (
            (self.declare_parameter("q1_min", 0.5236).value,
             self.declare_parameter("q1_max", 2.9671).value),
            (self.declare_parameter("q4_min", 0.1745).value,
             self.declare_parameter("q4_max", 2.6180).value),
        )
        torque_on_start = bool(self.declare_parameter("torque_on_start", True).value)
        torque_text = "activé" if torque_on_start else "coupé"

        from dynamixel_sdk import COMM_SUCCESS, PacketHandler, PortHandler
        self._ok = COMM_SUCCESS
        self.port = PortHandler(port)
        if not self.port.openPort() or not self.port.setBaudRate(baud):
            raise SystemExit(f"Impossible d'ouvrir {port} à {baud} bauds : adaptateur branché ?")
        self.pk = PacketHandler(PROTOCOL)
        self.ids = (int(self.calib[0]["id"]), int(self.calib[1]["id"]))

        # Position actuelle = première consigne, puis vitesse limitée, puis couple activé
        ticks = [self.read_tick(i) for i in self.ids]
        if None in ticks:
            raise SystemExit(f"Les moteurs {self.ids} ne répondent pas sur {port} à {baud} bauds")
        self.last_q = [tick_to_rad(t, c) for t, c in zip(ticks, self.calib)]
        self.last_time = self.get_clock().now()
        # Vitesse d'abord, puis consigne VÉRIFIÉE (relue dans le moteur) : si elle n'est pas
        # passée, le moteur partirait vers son ancienne consigne dès le couple activé.
        for dxl_id, tick in zip(self.ids, ticks):
            self.write(dxl_id, ADDR_MOVING_SPEED, speed_units(max_speed), 2)
            if not self.set_goal_checked(dxl_id, tick):
                self.release()
                raise SystemExit(
                    f"Consigne initiale du moteur {dxl_id} impossible à écrire : couple NON "
                    "activé. Vérifier le câble et l'alimentation, puis relancer.")
        if torque_on_start:
            for dxl_id in self.ids:
                self.write(dxl_id, ADDR_TORQUE_ENABLE, 1, 1)

        self.state_pub = self.create_publisher(JointState, STATE_TOPIC, 10)
        self.create_subscription(Float64MultiArray, COMMAND_TOPIC, self.on_command, 10)
        self.create_timer(1.0 / rate_hz, self.publish_state)
        self.get_logger().info(
            f"dxl_bridge prêt : moteurs {self.ids} sur {port} à {baud} bauds, "
            f"q1 = {math.degrees(self.last_q[0]):.1f}°, q4 = {math.degrees(self.last_q[1]):.1f}°, "
            f"vitesse max {max_speed:.2f} rad/s, couple {torque_text}")

    # ------------------------------------------------------------------ bus
    # Un paquet abîmé (parasite, câble) fait parfois lever une exception au SDK au lieu
    # d'un code d'erreur : on vide le port et on continue avec la dernière valeur connue.
    def read_tick(self, dxl_id):
        try:
            value, result, error = self.pk.read2ByteTxRx(
                self.port, dxl_id, ADDR_PRESENT_POSITION)
        except (IndexError, OSError, ValueError):
            result, error = None, 0
        if result != self._ok or error:
            self.port.clearPort()
            self.get_logger().warn(
                f"lecture du moteur {dxl_id} impossible", throttle_duration_sec=2.0)
            return None
        return value

    def write(self, dxl_id, address, value, size):
        try:
            if size == 1:
                result, error = self.pk.write1ByteTxRx(self.port, dxl_id, address, value)
            else:
                result, error = self.pk.write2ByteTxRx(self.port, dxl_id, address, value)
        except (IndexError, OSError, ValueError):
            result, error = None, 0
        if result != self._ok or error:
            self.port.clearPort()
            detail = self.pk.getRxPacketError(error) if error else "pas de réponse"
            self.get_logger().warn(
                f"écriture (adresse {address}) du moteur {dxl_id} impossible : {detail}",
                throttle_duration_sec=2.0)
            return False
        return True

    def set_goal_checked(self, dxl_id, tick, tries=5):
        """Écrit la consigne et la relit dans le moteur ; True si elle y est bien."""
        for _ in range(tries):
            self.write(dxl_id, ADDR_GOAL_POSITION, tick, 2)
            try:
                value, result, _ = self.pk.read2ByteTxRx(self.port, dxl_id, ADDR_GOAL_POSITION)
            except (IndexError, OSError, ValueError):
                result = None
            if result == self._ok and value == tick:
                return True
            self.port.clearPort()
        return False

    # ------------------------------------------------------------- ROS 2
    def on_command(self, msg):
        if len(msg.data) != 2 or not all(math.isfinite(q) for q in msg.data):
            self.get_logger().warn("commande ignorée : il faut [q1, q4] en rad",
                                   throttle_duration_sec=2.0)
            return
        for q, (q_min, q_max), c, dxl_id in zip(msg.data, self.limits, self.calib, self.ids):
            if not q_min <= q <= q_max:
                self.get_logger().warn(
                    f"consigne {math.degrees(q):.1f}° hors débattement du moteur {dxl_id} : "
                    "bornée", throttle_duration_sec=2.0)
            self.write(dxl_id, ADDR_GOAL_POSITION, rad_to_tick(min(max(q, q_min), q_max), c), 2)

    def publish_state(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9
        q = list(self.last_q)
        for k, (dxl_id, c) in enumerate(zip(self.ids, self.calib)):
            tick = self.read_tick(dxl_id)
            if tick is not None:
                q[k] = tick_to_rad(tick, c)
        msg = JointState()
        msg.header.stamp = now.to_msg()
        msg.name = list(JOINTS)
        msg.position = q
        msg.velocity = [(a - b) / dt if dt > 0.0 else 0.0 for a, b in zip(q, self.last_q)]
        msg.effort = [0.0, 0.0]
        self.state_pub.publish(msg)
        self.last_q, self.last_time = q, now

    def release(self):
        """Coupe le couple des deux moteurs (jusqu'à 3 essais chacun) et ferme le port."""
        for dxl_id in self.ids:
            for _ in range(3):
                if self.write(dxl_id, ADDR_TORQUE_ENABLE, 0, 1):
                    break
        self.port.closePort()


def main():
    rclpy.init()
    node = None
    try:
        node = DxlBridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.release()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
