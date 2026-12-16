"""Robot RÉEL : moteurs Dynamixel + ros2_control + pen_controller (+ writer ou drawer).

    ros2 launch five_bars_control real.launch.py calibration:=/ws/src/dynamixel_calibration.yaml
        [drawing:=none|insa|circle] [rviz:=true] [max_velocity:=1.0] [max_acceleration:=5.0]
        [motor_max_speed:=1.0] [insa_scale:=0.8]

Comme ros2_control_sim.launch.py, mais le simulateur MuJoCo est remplacé par dxl_bridge,
qui parle aux moteurs sur les mêmes topics :

  drawer --/pen_target--> pen_controller (vitesse et accélération limitées)
      --/forward_position_controller/commands--> ros2_control (MujocoTopicSystem)
      --/five_bars/joint_commands--> dxl_bridge --> moteurs AX-12A
  moteurs --> dxl_bridge --/five_bars/sim/actuated_joint_states--> ros2_control
      --> joint_state_broadcaster --> state_updater --/joint_states--> RViz, pen_trace

Par défaut drawing:=none : le robot garde sa position, couple activé. Pour bouger, envoyer
une cible à la main :
    ros2 topic pub --once /pen_target geometry_msgs/msg/Point "{x: 0.07, y: 0.18, z: 0.0}"
ou relancer avec drawing:=circle (cercle de drawer.yaml) ou drawing:=insa.

drawing:=insa lance insa_reel au lieu de writer : sur le robot réel, le bras droit ne peut
pas s'ouvrir vers l'extérieur (moteur monté avec la position 0 bras vertical, zone morte
de l'AX-12A au-delà). insa_reel écrit INSA (à l'échelle insa_scale) dans l'autre posture,
bras droit replié vers la gauche, en pilotant directement les angles ; dxl_bridge accepte
alors q4 jusqu'à 200°.
Ctrl+C coupe le couple des moteurs.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import (IfCondition, LaunchConfigurationEquals,
                               LaunchConfigurationNotEquals)
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
import yaml

GEOMETRY_KEYS = ("l0", "l1", "l2", "l3", "l4", "pen_dx", "pen_dy")
Q4_MAX_FOLDED = 3.4907  # 200° : posture « bras droit replié » de insa_reel


def _geometry_yaml():
    share = get_package_share_directory("five_bars_description")
    with open(os.path.join(share, "config", "geometry.yaml")) as f:
        return yaml.safe_load(f)


def _limits(data):
    lim = data["limits"]
    return {
        "q1_min": float(lim["q1"][0]), "q1_max": float(lim["q1"][1]),
        "q4_min": float(lim["q4"][0]), "q4_max": float(lim["q4"][1]),
    }


def _share(package, *path):
    return PathJoinSubstitution([FindPackageShare(package), *path])


def generate_launch_description():
    data = _geometry_yaml()
    limits = _limits(data)
    pen_controller_params = {f"geometry.{k}": float(data["geometry"][k]) for k in GEOMETRY_KEYS}
    pen_controller_params.update({f"limits.{k}": v for k, v in limits.items()})
    pen_controller_params.update({
        "limits.max_velocity": ParameterValue(LaunchConfiguration("max_velocity"),
                                              value_type=float),
        "limits.max_acceleration": ParameterValue(LaunchConfiguration("max_acceleration"),
                                                  value_type=float),
    })
    robot_description = ParameterValue(Command([
        "xacro ", _share("five_bars_description", "urdf", "five_bars.urdf.xacro"),
        " ros2_control:=true"]), value_type=str)
    controllers = _share("five_bars_bringup", "config", "controllers.yaml")
    motor_max_speed = ParameterValue(LaunchConfiguration("motor_max_speed"), value_type=float)

    return LaunchDescription([
        DeclareLaunchArgument("calibration",
                              description="fichier écrit par dxl_calibration.py calib"),
        DeclareLaunchArgument("drawing", default_value="none",
                              description="none (immobile), circle (drawer) ou insa (insa_reel)"),
        DeclareLaunchArgument("rviz", default_value="true", description="lancer RViz"),
        DeclareLaunchArgument("max_velocity", default_value="1.0",
                              description="vitesse max des moteurs dans pen_controller (rad/s)"),
        DeclareLaunchArgument("max_acceleration", default_value="5.0",
                              description="accélération max dans pen_controller (rad/s²)"),
        DeclareLaunchArgument("motor_max_speed", default_value="1.0",
                              description="vitesse max réglée dans les moteurs (rad/s)"),
        DeclareLaunchArgument("insa_scale", default_value="0.8",
                              description="taille d'INSA avec drawing:=insa (1.0 = 67.5 x 25 mm)"),
        # Les moteurs, à la place du simulateur (q4 jusqu'à 200° pour insa_reel)
        Node(package="five_bars_hardware", executable="dxl_bridge.py", output="screen",
             parameters=[dict(limits, calibration=LaunchConfiguration("calibration"),
                              max_speed=motor_max_speed)],
             condition=LaunchConfigurationNotEquals("drawing", "insa")),
        Node(package="five_bars_hardware", executable="dxl_bridge.py", output="screen",
             parameters=[dict(limits, calibration=LaunchConfiguration("calibration"),
                              max_speed=motor_max_speed,
                              q4_max=max(limits["q4_max"], Q4_MAX_FOLDED))],
             condition=LaunchConfigurationEquals("drawing", "insa")),
        # ros2_control, comme en simulation
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": robot_description}]),
        Node(package="controller_manager", executable="ros2_control_node", output="screen",
             parameters=[controllers]),
        Node(package="controller_manager", executable="spawner", output="screen",
             arguments=["joint_state_broadcaster", "forward_position_controller",
                        "--controller-manager", "/controller_manager"]),
        # État complet de la chaîne fermée (pivots passifs calculés) -> /joint_states -> TF
        Node(package="five_bars_mujoco", executable="state_updater", output="screen",
             parameters=[{"input_topic": "/joint_state_broadcaster/joint_states"}]),
        # Pilotage du stylo
        Node(package="five_bars_control", executable="pen_controller", output="screen",
             parameters=[pen_controller_params]),
        Node(package="five_bars_control", executable="pen_trace", output="screen"),
        Node(package="five_bars_control", executable="insa_reel.py", output="screen",
             parameters=[{"scale": ParameterValue(LaunchConfiguration("insa_scale"),
                                                  value_type=float)}],
             condition=LaunchConfigurationEquals("drawing", "insa")),
        Node(package="five_bars_control", executable="drawer", output="screen",
             parameters=[_share("five_bars_control", "config", "drawer.yaml")],
             condition=LaunchConfigurationEquals("drawing", "circle")),
        Node(package="rviz2", executable="rviz2", output="log",
             arguments=["-d", _share("five_bars_control", "rviz", "draw.rviz")],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
