# SPDX-License-Identifier: Apache-2.0
"""Headless Gazebo bringup for both SO-101 arms.

Server only: `gz sim -s -r` with the Bullet Featherstone engine.
No gz-gui, no RViz, no DISPLAY. Mock hardware stays on headless.launch.py.

The robot description is the same dual xacro as the mock launch, with
ros2_control_hardware_type:=gazebo. Material names are de-duplicated
the same way as headless.launch.py before anything parses the URDF.
Mesh URIs are rewritten to file:// only on the spawn string so Gazebo
can load STL collisions without a GUI resource server. MoveIt and
robot_state_publisher keep package:// URIs.
"""

import os
import re
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, RegisterEventHandler, SetEnvironmentVariable, TimerAction
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def _drop_duplicate_material_defs(urdf_xml):
    """Drop repeated full <material> definitions.

    Same rule as headless.launch.py. so_arm101_macro.xacro defines
    materials named 3d_printed and sts3215 on every instantiation.
    urdfdom rejects a second definition that also carries a color.
    Childless reference tags are kept.
    """
    root = ET.fromstring(urdf_xml)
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


def _resolve_package_meshes(urdf_xml):
    """Rewrite package://mesh URIs to absolute file:// paths for gz sim."""

    def _replace(match):
        package = match.group(1)
        rest = match.group(2)
        share = get_package_share_directory(package)
        return "file://" + os.path.join(share, rest)

    return re.sub(r"package://([^/\"'\s]+)/([^\"'\s<]+)", _replace, urdf_xml)


def generate_launch_description():
    share = get_package_share_directory("coopfab_twoarm_check")
    description_xacro = os.path.join(share, "urdf", "so101_dual_close.urdf.xacro")
    ros2_controllers_path = os.path.join(share, "config", "ros2_controllers.yaml")
    world = os.path.join(share, "worlds", "coopfab_empty.sdf")
    description_share = get_package_share_directory("so_arm101_description")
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

    moveit_config = (
        MoveItConfigsBuilder("so101_dual", package_name="coopfab_twoarm_check")
        .robot_description(
            file_path=description_xacro,
            mappings={
                "ros2_control_hardware_type": "gazebo",
                "simulation_controllers": ros2_controllers_path,
            },
        )
        .robot_description_semantic(file_path="config/so101_dual.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    description = moveit_config.robot_description.get("robot_description")
    if isinstance(description, str):
        description = _drop_duplicate_material_defs(description)
        moveit_config.robot_description["robot_description"] = description
    spawn_description = _resolve_package_meshes(description)
    sim_time = {"use_sim_time": True}

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict(), sim_time],
    )
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[moveit_config.robot_description, sim_time],
    )
    watchdog = Node(
        package="coopfab_twoarm_check",
        executable="watchdog",
        name="coopfab_watchdog",
        output="screen",
        parameters=[sim_time],
    )
    print_head = Node(
        package="coopfab_twoarm_check",
        executable="fake_print_head",
        name="fake_print_head",
        output="screen",
        parameters=[sim_time],
    )

    # Controller manager is the gz_ros2_control plugin inside gz sim, not
    # a separate ros2_control_node. Spawners run only after the model exists.
    spawner_args = [
        "--controller-manager",
        "/controller_manager",
        "--controller-manager-timeout",
        "180",
    ]
    joint_state_spawner = Node(
        package="coopfab_twoarm_check",
        executable="retry_spawner",
        arguments=[
            "left_joint_state_broadcaster",
            "right_joint_state_broadcaster",
            *spawner_args,
            "--param-file",
            ros2_controllers_path,
        ],
        parameters=[sim_time],
        output="screen",
    )
    arm_spawner = Node(
        package="coopfab_twoarm_check",
        executable="retry_spawner",
        arguments=[
            "left_joint_trajectory_controller",
            "right_joint_trajectory_controller",
            "left_gripper_controller",
            "right_gripper_controller",
            *spawner_args,
            "--param-file",
            ros2_controllers_path,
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
            spawn_description,
            "-name",
            "so101_dual",
            "-allow_renaming",
            "true",
        ],
    )
    clock_bridge = Node(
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
            "gz-physics-bullet-featherstone-plugin",
            world,
        ],
        output="screen",
        additional_env={
            "GZ_IP": "127.0.0.1",
            "GZ_PARTITION": "coopfab",
            "GZ_SIM_RESOURCE_PATH": resource_path,
            "GZ_SIM_SYSTEM_PLUGIN_PATH": plugin_path,
        },
    )

    def _after_spawn(event, _context):
        if event.returncode != 0:
            return []
        return [joint_state_spawner]

    def _after_joint_states(event, _context):
        if event.returncode != 0:
            return []
        return [arm_spawner]

    # Let the server publish /clock before use_sim_time nodes start.
    robot_nodes = TimerAction(
        period=5.0,
        actions=[
            robot_state_publisher,
            move_group_node,
            watchdog,
            print_head,
            gz_spawn,
        ],
    )

    return LaunchDescription(
        [
            SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST"),
            SetEnvironmentVariable("GZ_IP", "127.0.0.1"),
            SetEnvironmentVariable("GZ_PARTITION", "coopfab"),
            gz_sim,
            clock_bridge,
            robot_nodes,
            RegisterEventHandler(OnProcessExit(target_action=gz_spawn, on_exit=_after_spawn)),
            RegisterEventHandler(
                OnProcessExit(target_action=joint_state_spawner, on_exit=_after_joint_states)
            ),
        ]
    )
