# SPDX-License-Identifier: Apache-2.0
"""Headless dual-Panda bringup.

Same nodes as dual_arm_panda_moveit_config 3.1.0 demo.launch.py, without RViz:
move_group, robot_state_publisher, ros2_control_node on the stock mock
hardware, and spawners for joint_state_broadcaster, left_arm_controller, and
right_arm_controller. robot_description is this package's close-base xacro
(bases 0.70 m apart). See urdf/dual_panda_close.urdf.xacro for the shared band.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    share = get_package_share_directory("coopfab_twoarm_check")
    description_xacro = os.path.join(share, "urdf", "dual_panda_close.urdf.xacro")
    panda_share = get_package_share_directory("dual_arm_panda_moveit_config")
    ros2_controllers_path = os.path.join(panda_share, "config", "ros2_controllers.yaml")

    # The builder warns that it cannot infer config/dual_arm_panda.urdf and
    # config/dual_arm_panda.srdf. Those defaults are not loaded. file_path
    # below selects this package's close-base xacro and the stock
    # config/panda.srdf. OMPL comes from the stock config/ompl_planning.yaml.
    # moveit_controllers.yaml is passed here; ros2_controllers.yaml is passed
    # to the controller manager below. Both are stock dual_arm_panda files.
    moveit_config = (
        MoveItConfigsBuilder("dual_arm_panda")
        .robot_description(file_path=description_xacro)
        .robot_description_semantic(file_path="config/panda.srdf")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    # The stock ompl yaml names the single-arm groups. Point the real groups
    # at those planner configs so left_panda_arm / right_panda_arm can plan.
    ompl = moveit_config.planning_pipelines.get("ompl", {})
    if "panda_arm" in ompl:
        ompl.setdefault("left_panda_arm", ompl["panda_arm"])
        ompl.setdefault("right_panda_arm", ompl["panda_arm"])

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

    # The stock yaml has controller types under controller_manager and joint
    # lists under left_arm_controller / right_arm_controller. It has no
    # joint_state_broadcaster parameter block. Passing that file to the
    # joint-state spawner makes some Jazzy spawners abort on the missing key.
    # The broadcaster publishes every state interface with its defaults.
    spawner_args = [
        "--controller-manager",
        "/controller_manager",
        "--controller-manager-timeout",
        "120",
    ]
    joint_state_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", *spawner_args],
        output="screen",
    )
    arm_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "left_arm_controller",
            "right_arm_controller",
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
