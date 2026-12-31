# SPDX-License-Identifier: Apache-2.0
"""Headless mobile SO-101 floor print.

One placeholder diff-drive base, Nav2 on a static map, and the floor
coordinator. No MoveIt, no camera, no lidar. The dual-arm launches are
unchanged. DART is this world only; the dual-arm world stays on Bullet
Featherstone.

Arm collision tags are removed on the spawn string. The chassis, wheels,
and caster still collide with the floor. Upstream arm inertials stay.
"""

import os
import re
import xml.etree.ElementTree as ET

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, RegisterEventHandler, SetEnvironmentVariable, TimerAction
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node

from coopfab_twoarm_check.floor_geom import CHASSIS_ENTITY, SPAWN_Z, build_floor_job


def _robot_xml(urdf_xml):
    """Drop an XML declaration so ElementTree can parse a unicode string."""
    start = urdf_xml.find("<robot")
    if start > 0:
        return urdf_xml[start:]
    return urdf_xml


def _drop_duplicate_material_defs(urdf_xml):
    """Drop repeated full <material> definitions.

    so_arm101_macro.xacro defines materials named 3d_printed and sts3215
    on every instantiation. urdfdom rejects a second definition that
    also carries a color. Childless reference tags are kept.
    """
    root = ET.fromstring(_robot_xml(urdf_xml))
    parent_of = {child: parent for parent in root.iter() for child in list(parent)}
    seen = set()
    for material in list(root.iter("material")):
        name = material.get("name")
        has_body = len(list(material)) > 0
        if not name or not has_body:
            continue
        if name in seen:
            parent_of[material].remove(material)
        else:
            seen.add(name)
    return ET.tostring(root, encoding="unicode")


def _drop_arm_collisions(urdf_xml):
    """Remove left_ arm collisions so the gripper mesh misses the floor.

    Wheel, caster, and chassis collisions stay. Drive wheels are named
    drive_* so this left_ prefix does not remove them. self_collide is
    already false. This is a sim spawn edit, not an upstream URDF edit.
    """
    root = ET.fromstring(_robot_xml(urdf_xml))
    for link in list(root.iter("link")):
        name = link.get("name") or ""
        if not name.startswith("left_"):
            continue
        for child in list(link):
            if child.tag == "collision":
                link.remove(child)
    return ET.tostring(root, encoding="unicode")


def _resolve_package_meshes(urdf_xml):
    """Rewrite package:// mesh URIs to absolute file:// paths for gz sim."""

    def _replace(match):
        package = match.group(1)
        rest = match.group(2)
        share = get_package_share_directory(package)
        return "file://" + os.path.join(share, rest)

    return re.sub(r"package://([^/\"'\s]+)/([^\"'\s<]+)", _replace, urdf_xml)


def generate_launch_description():
    share = get_package_share_directory("coopfab_twoarm_check")
    description_xacro = os.path.join(share, "urdf", "so101_mobile.urdf.xacro")
    controllers = os.path.join(share, "config", "mobile_controllers.yaml")
    world = os.path.join(share, "worlds", "floor_print.sdf")
    map_yaml = os.path.join(share, "config", "floor_map.yaml")
    nav_template = os.path.join(share, "config", "nav2_floor.yaml")
    description_share = get_package_share_directory("so_arm101_description")
    job = build_floor_job()
    start = job["start_pose"]

    resource_path = os.pathsep.join(
        part
        for part in (
            os.path.dirname(description_share),
            description_share,
            os.environ.get("GZ_SIM_RESOURCE_PATH", ""),
        )
        if part
    )
    plugin_path = os.pathsep.join(
        part
        for part in (
            os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH", ""),
            os.environ.get("LD_LIBRARY_PATH", ""),
        )
        if part
    )
    sim_time = {"use_sim_time": True}

    with open(nav_template, encoding="utf-8") as handle:
        nav_text = handle.read().replace("__FLOOR_MAP_YAML__", map_yaml)
    nav_params = "/tmp/coopfab_nav2_floor.yaml"
    with open(nav_params, "w", encoding="utf-8") as handle:
        handle.write(nav_text)

    robot_xml = xacro.process_file(
        description_xacro,
        mappings={
            "ros2_control_hardware_type": "gazebo",
            "simulation_controllers": controllers,
        },
    ).toxml()
    robot_xml = _drop_duplicate_material_defs(robot_xml)
    spawn_xml = _resolve_package_meshes(_drop_arm_collisions(robot_xml))

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_xml}, sim_time],
    )
    coordinator = Node(
        package="coopfab_twoarm_check",
        executable="floor_coordinator",
        name="floor_coordinator",
        output="screen",
        parameters=[sim_time],
    )
    spawner_args = [
        "--controller-manager",
        "/controller_manager",
        "--controller-manager-timeout",
        "180",
    ]
    joint_state_spawner = Node(
        package="coopfab_twoarm_check",
        executable="retry_spawner",
        arguments=["joint_state_broadcaster", *spawner_args, "--param-file", controllers],
        parameters=[sim_time],
        output="screen",
    )
    arm_spawner = Node(
        package="coopfab_twoarm_check",
        executable="retry_spawner",
        arguments=[
            "left_joint_trajectory_controller",
            "left_gripper_controller",
            "mobile_base_controller",
            *spawner_args,
            "--param-file",
            controllers,
        ],
        parameters=[sim_time],
        output="screen",
    )
    gz_spawn = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-string",
            spawn_xml,
            "-name",
            CHASSIS_ENTITY,
            "-x",
            f"{start[0]:.6f}",
            "-y",
            f"{start[1]:.6f}",
            "-z",
            f"{SPAWN_Z:.6f}",
            "-Y",
            "0.0",
            "-allow_renaming",
            "false",
        ],
    )
    bridges = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        output="screen",
    )
    gz_sim = ExecuteProcess(
        cmd=[
            "gz",
            "sim",
            "-s",
            "-r",
            "-v",
            "3",
            "--physics-engine",
            "gz-physics-dartsim-plugin",
            world,
        ],
        output="screen",
        additional_env={
            "GZ_IP": "127.0.0.1",
            "GZ_PARTITION": "coopfab_floor",
            "GZ_SIM_RESOURCE_PATH": resource_path,
            "GZ_SIM_SYSTEM_PLUGIN_PATH": plugin_path,
        },
    )

    cmd_remap = [("cmd_vel", "cmd_vel_nav"), ("odom", "/mobile_base_controller/odom")]
    odom_remap = [("odom", "/mobile_base_controller/odom")]

    def _nav(package, executable, name, remappings):
        return Node(
            package=package,
            executable=executable,
            name=name,
            output="screen",
            parameters=[nav_params],
            remappings=remappings,
        )

    nav_nodes = [
        _nav("nav2_map_server", "map_server", "map_server", []),
        _nav("nav2_controller", "controller_server", "controller_server", cmd_remap),
        _nav("nav2_planner", "planner_server", "planner_server", []),
        _nav("nav2_behaviors", "behavior_server", "behavior_server", cmd_remap),
        _nav("nav2_bt_navigator", "bt_navigator", "bt_navigator", odom_remap),
        _nav("nav2_lifecycle_manager", "lifecycle_manager", "lifecycle_manager_floor", []),
    ]

    def _after_spawn(event, _context):
        if event.returncode != 0:
            return []
        return [joint_state_spawner]

    def _after_joint_states(event, _context):
        if event.returncode != 0:
            return []
        return [arm_spawner]

    def _after_arms(event, _context):
        if event.returncode != 0:
            return []
        return [coordinator, TimerAction(period=3.0, actions=nav_nodes)]

    robot_nodes = TimerAction(
        period=8.0,
        actions=[robot_state_publisher, gz_spawn],
    )

    return LaunchDescription(
        [
            SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST"),
            SetEnvironmentVariable("GZ_IP", "127.0.0.1"),
            SetEnvironmentVariable("GZ_PARTITION", "coopfab_floor"),
            SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", resource_path),
            gz_sim,
            bridges,
            robot_nodes,
            RegisterEventHandler(OnProcessExit(target_action=gz_spawn, on_exit=_after_spawn)),
            RegisterEventHandler(
                OnProcessExit(target_action=joint_state_spawner, on_exit=_after_joint_states)
            ),
            RegisterEventHandler(OnProcessExit(target_action=arm_spawner, on_exit=_after_arms)),
        ]
    )
