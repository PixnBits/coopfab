# SPDX-License-Identifier: Apache-2.0
"""Headless dual SO-101 bringup.

Nodes: move_group, robot_state_publisher, ros2_control_node on mock
hardware, the watchdog, and spawners. No RViz.

Prefixes left_ and right_ are fixed in urdf/so101_dual_close.urdf.xacro.
Upstream's controllers_bringup launch maps its namespace argument onto the
xacro prefix; this file does not. Each arm has its own joint-state
broadcaster, trajectory controller, and gripper controller. Both
broadcasters publish /joint_states, restricted to that arm's joints.

Spawn order: both broadcasters, then the trajectory and gripper controllers.
"""

import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def _drop_duplicate_material_defs(urdf_xml):
    """Drop repeated full <material> definitions.

    so_arm101_macro.xacro defines materials named 3d_printed and sts3215 on
    every instantiation. urdfdom rejects a second definition that also
    carries a color. Childless reference tags are kept.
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


def generate_launch_description():
    share = get_package_share_directory("coopfab_twoarm_check")
    description_xacro = os.path.join(share, "urdf", "so101_dual_close.urdf.xacro")
    ros2_controllers_path = os.path.join(share, "config", "ros2_controllers.yaml")

    # package_name is this package, not a *_moveit_config package. There is
    # no upstream so_arm101_moveit_config. File paths below are the composed
    # dual-arm configs. planning_scene_monitor stays at the builder default,
    # which publishes /monitored_planning_scene.
    moveit_config = (
        MoveItConfigsBuilder("so101_dual", package_name="coopfab_twoarm_check")
        .robot_description(file_path=description_xacro)
        .robot_description_semantic(file_path="config/so101_dual.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    description = moveit_config.robot_description.get("robot_description")
    if isinstance(description, str):
        moveit_config.robot_description["robot_description"] = _drop_duplicate_material_defs(description)

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict()],
    )
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[moveit_config.robot_description],
    )
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[ros2_controllers_path],
        remappings=[
            ("/controller_manager/robot_description", "/robot_description"),
        ],
        output="screen",
    )
    watchdog = Node(
        package="coopfab_twoarm_check",
        executable="watchdog",
        name="coopfab_watchdog",
        output="screen",
    )

    spawner_args = [
        "--controller-manager",
        "/controller_manager",
        "--controller-manager-timeout",
        "120",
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
        output="screen",
    )

    def _after_joint_states(event, _context):
        if event.returncode != 0:
            return []
        return [arm_spawner]

    return LaunchDescription(
        [
            SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST"),
            robot_state_publisher,
            move_group_node,
            ros2_control_node,
            watchdog,
            joint_state_spawner,
            RegisterEventHandler(
                OnProcessExit(target_action=joint_state_spawner, on_exit=_after_joint_states)
            ),
        ]
    )
