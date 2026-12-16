"""Simulation + pen_controller + writer : le robot écrit "INSA".

    ros2 launch five_bars_control write.launch.py [rviz:=true] [use_viewer:=true] [sim:=true]

  writer --/pen_target--> pen_controller --/forward_position_controller/commands--> ros2_control
  writer --/pen_down----> pen_trace (ne trace que quand le stylo est baissé)

La géométrie et les débattements passés à pen_controller sont lus dans
five_bars_description/config/geometry.yaml (source unique du projet).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import yaml

GEOMETRY_KEYS = ("l0", "l1", "l2", "l3", "l4", "pen_dx", "pen_dy")


def _pen_controller_params():
    share = get_package_share_directory("five_bars_description")
    with open(os.path.join(share, "config", "geometry.yaml")) as f:
        data = yaml.safe_load(f)
    g, lim = data["geometry"], data["limits"]
    params = {f"geometry.{k}": float(g[k]) for k in GEOMETRY_KEYS}
    params.update({
        "limits.q1_min": float(lim["q1"][0]), "limits.q1_max": float(lim["q1"][1]),
        "limits.q4_min": float(lim["q4"][0]), "limits.q4_max": float(lim["q4"][1]),
    })
    return params


def _share(package, *path):
    return PathJoinSubstitution([FindPackageShare(package), *path])


def generate_launch_description():
    sim = LaunchConfiguration("sim")
    sim_launch = _share("five_bars_bringup", "launch", "ros2_control_sim.launch.py")
    writer_params = _share("five_bars_control", "config", "insa.yaml")
    rviz_config = _share("five_bars_control", "rviz", "draw.rviz")
    return LaunchDescription([
        DeclareLaunchArgument("sim", default_value="true",
                              description="lancer aussi la simulation"),
        DeclareLaunchArgument("rviz", default_value="true", description="lancer RViz"),
        DeclareLaunchArgument("use_viewer", default_value="true", description="viewer 3D MuJoCo"),
        Node(package="rviz2", executable="rviz2", output="log", arguments=["-d", rviz_config],
             condition=IfCondition(LaunchConfiguration("rviz"))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(sim_launch),
            launch_arguments={"rviz": "false",
                              "use_viewer": LaunchConfiguration("use_viewer")}.items(),
            condition=IfCondition(sim)),
        Node(package="five_bars_control", executable="pen_controller", output="screen",
             parameters=[_pen_controller_params()]),
        Node(package="five_bars_control", executable="writer", output="screen",
             parameters=[writer_params]),
        Node(package="five_bars_control", executable="pen_trace", output="screen"),
    ])
