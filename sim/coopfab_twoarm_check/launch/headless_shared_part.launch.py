# SPDX-License-Identifier: Apache-2.0
"""Two bases, one shared part, one Gazebo world.

The fleet launch starts lifecycle_bringup instead of nav2_lifecycle_manager.
Controller and Nav2 yaml use a coopfab_shared prefix so a fleet run
cannot clobber them. The lane map stays at
/tmp/coopfab_fleet_<name>_lane.yaml because the coordinator slot
hardcodes that path and rewrites it before each Nav2 goal.

Arms spawn at the print seed. The zero pose points each nozzle into the
other chassis, inside the 0.10 m arm-clearance proxy, before any arm
goal is allowed. The seed is the spawn configuration, not a trajectory.
"""

import os
import re
import xml.etree.ElementTree as ET

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, RegisterEventHandler, SetEnvironmentVariable, TimerAction
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node

from coopfab_twoarm_check.floor_geom import PRINT_SEED, SPAWN_Z
from coopfab_twoarm_check.shared_part import build_shared_layout
from coopfab_twoarm_check.fleet_geom import write_lane_map

_SEED_JOINTS = {
    "shoulder_pan_joint": PRINT_SEED[0],
    "shoulder_lift_joint": PRINT_SEED[1],
    "elbow_flex_joint": PRINT_SEED[2],
    "wrist_flex_joint": PRINT_SEED[3],
    "wrist_roll_joint": PRINT_SEED[4],
}


def _robot_xml(urdf_xml):
    start = urdf_xml.find("<robot")
    if start > 0:
        return urdf_xml[start:]
    return urdf_xml


def _drop_duplicate_material_defs(urdf_xml):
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


def _drop_arm_collisions(urdf_xml, arm_prefix):
    """Drop collisions on links that belong to this robot's arm prefix."""
    root = ET.fromstring(_robot_xml(urdf_xml))
    for link in list(root.iter("link")):
        name = link.get("name") or ""
        if arm_prefix not in name:
            continue
        for child in list(link):
            if child.tag == "collision":
                link.remove(child)
    return ET.tostring(root, encoding="unicode")


def _resolve_package_meshes(urdf_xml):
    def _replace(match):
        package = match.group(1)
        rest = match.group(2)
        share = get_package_share_directory(package)
        return "file://" + os.path.join(share, rest)

    return re.sub(r"package://([^/\"'\s]+)/([^\"'\s<]+)", _replace, urdf_xml)


def _local_tag(tag):
    return tag.rsplit("}", 1)[-1]


def _seed_initial_joints(urdf_xml, arm_prefix):
    """Put PRINT_SEED on each arm position state interface.

    gz_ros2_control copies that initial_value into a JointPositionReset
    and into the position command. The SDF axis initial_position tag has
    no implementation in this sdformat, so writing it does not move the
    joint. This is a spawn state, not a trajectory.
    """
    root = ET.fromstring(_robot_xml(urdf_xml))
    seeded = 0
    for joint in root.iter("joint"):
        name = joint.get("name") or ""
        value = None
        for short, seed in _SEED_JOINTS.items():
            if name == f"{arm_prefix}{short}":
                value = seed
                break
        if value is None:
            continue
        text = f"{float(value):.6f}"
        for child in list(joint):
            if _local_tag(child.tag) == "param" and child.get("name") == "initial_position":
                child.text = text
            if _local_tag(child.tag) != "state_interface" or child.get("name") != "position":
                continue
            param = next(
                (
                    node
                    for node in list(child)
                    if _local_tag(node.tag) == "param" and node.get("name") == "initial_value"
                ),
                None,
            )
            if param is None:
                param = ET.SubElement(child, "param")
                param.set("name", "initial_value")
            param.text = text
            seeded += 1
    if seeded != len(_SEED_JOINTS):
        raise RuntimeError(f"spawn seed wrote {seeded} position interfaces for {arm_prefix}")
    return ET.tostring(root, encoding="unicode")


def _prefix_param_keys(text, namespace):
    """Absolute node names. A namespaced node ignores a root-level key."""
    loaded = yaml.safe_load(text)
    prefixed = {f"/{namespace}/{key}": value for key, value in loaded.items()}
    return yaml.safe_dump(prefixed, sort_keys=False)


def _controller_yaml(stock_text, namespace, arm_prefix, wheel_prefix):
    text = stock_text
    text = text.replace("odom_frame_id: odom", f"odom_frame_id: {namespace}/odom")
    text = text.replace("base_frame_id: base_link", f"base_frame_id: {namespace}/base_link")
    for joint in (
        "shoulder_pan_joint",
        "shoulder_lift_joint",
        "elbow_flex_joint",
        "wrist_flex_joint",
        "wrist_roll_joint",
        "gripper_joint",
    ):
        text = text.replace(f"left_{joint}", f"{arm_prefix}{joint}")
    text = text.replace("drive_left_wheel_joint", f"{wheel_prefix}drive_left_wheel_joint")
    text = text.replace("drive_right_wheel_joint", f"{wheel_prefix}drive_right_wheel_joint")
    return _prefix_param_keys(text, namespace)


def _nav_yaml(stock_text, map_yaml, namespace):
    text = stock_text.replace("__FLOOR_MAP_YAML__", map_yaml)
    text = text.replace("robot_base_frame: base_link", f"robot_base_frame: {namespace}/base_link")
    text = text.replace(
        "odom_topic: /mobile_base_controller/odom",
        f"odom_topic: /{namespace}/mobile_base_controller/odom",
    )
    text = text.replace("global_frame: odom", f"global_frame: {namespace}/odom")
    text = text.replace("local_frame: odom", f"local_frame: {namespace}/odom")
    text = text.replace("lifecycle_manager_floor:", f"lifecycle_manager_{namespace}:")
    return _prefix_param_keys(text, namespace)


def generate_launch_description():
    share = get_package_share_directory("coopfab_twoarm_check")
    description_xacro = os.path.join(share, "urdf", "so101_mobile.urdf.xacro")
    controllers_stock = os.path.join(share, "config", "mobile_controllers.yaml")
    world = os.path.join(share, "worlds", "floor_print.sdf")
    nav_template_path = os.path.join(share, "config", "nav2_floor.yaml")
    description_share = get_package_share_directory("so_arm101_description")
    layout = build_shared_layout()
    with open(controllers_stock, encoding="utf-8") as handle:
        controller_stock = handle.read()
    with open(nav_template_path, encoding="utf-8") as handle:
        nav_stock = handle.read()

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
    robots = []
    for name in ("base_a", "base_b"):
        arm_prefix = f"{name}_left_"
        wheel_prefix = f"{name}_"
        controller_path = f"/tmp/coopfab_shared_{name}_controllers.yaml"
        with open(controller_path, "w", encoding="utf-8") as handle:
            handle.write(_controller_yaml(controller_stock, name, arm_prefix, wheel_prefix))
        # The slot map path is hardcoded in the fleet coordinator. The
        # shared prefix is only for the controller and Nav2 yaml.
        map_yaml = f"/tmp/coopfab_fleet_{name}_lane.yaml"
        map_pgm = f"/tmp/coopfab_fleet_{name}_lane.pgm"
        write_lane_map(map_yaml, map_pgm, layout)
        nav_path = f"/tmp/coopfab_shared_{name}_nav2.yaml"
        with open(nav_path, "w", encoding="utf-8") as handle:
            handle.write(_nav_yaml(nav_stock, map_yaml, name))
        robot_xml = xacro.process_file(
            description_xacro,
            mappings={
                "ros2_control_hardware_type": "gazebo",
                "simulation_controllers": controller_path,
                "arm_prefix": arm_prefix,
                "wheel_prefix": wheel_prefix,
                "hardware_name": f"{name}_left_SO_ARM101",
                "robot_namespace": name,
                "robot_description_topic": f"/{name}/robot_description",
                # SDF plugin name is the registered class. A suffix is not a class
                # and gz refuses to load the system.
                "gz_plugin_name": "gz_ros2_control::GazeboSimROS2ControlPlugin",
            },
        ).toxml()
        robot_xml = _drop_duplicate_material_defs(robot_xml)
        robot_xml = _seed_initial_joints(robot_xml, arm_prefix)
        spawn_xml = _resolve_package_meshes(_drop_arm_collisions(robot_xml, arm_prefix))
        pose = layout["spawns"][name]
        robots.append(
            {
                "name": name,
                "xml": robot_xml,
                "spawn_xml": spawn_xml,
                "pose": pose,
                "controllers": controller_path,
                "nav": nav_path,
            }
        )

    tf_remap = [("tf", "/tf"), ("tf_static", "/tf_static")]
    robot_publishers = []
    spawns = []
    for robot in robots:
        name = robot["name"]
        robot_publishers.append(
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                namespace=name,
                output="screen",
                parameters=[
                    {"robot_description": robot["xml"], "frame_prefix": f"{name}/"},
                    sim_time,
                ],
                remappings=[*tf_remap, ("robot_description", f"/{name}/robot_description")],
            )
        )
        spawns.append(
            Node(
                package="ros_gz_sim",
                executable="create",
                output="screen",
                arguments=[
                    "-string",
                    robot["spawn_xml"],
                    "-name",
                    name,
                    "-x",
                    f"{robot['pose'][0]:.6f}",
                    "-y",
                    f"{robot['pose'][1]:.6f}",
                    "-z",
                    f"{SPAWN_Z:.6f}",
                    "-Y",
                    f"{robot['pose'][2]:.6f}",
                    "-allow_renaming",
                    "false",
                ],
            )
        )

    def _spawners(kind):
        nodes = []
        for robot in robots:
            name = robot["name"]
            args = [
                "--controller-manager",
                f"/{name}/controller_manager",
                "--controller-manager-timeout",
                "180",
                "--param-file",
                robot["controllers"],
            ]
            if kind == "joints":
                controllers = ["joint_state_broadcaster"]
            else:
                controllers = [
                    "left_joint_trajectory_controller",
                    "left_gripper_controller",
                    "mobile_base_controller",
                ]
            nodes.append(
                Node(
                    package="coopfab_twoarm_check",
                    executable="retry_spawner",
                    # The spawner only applies /base_a/<controller> keys when its
                    # own namespace is /base_a. Root spawners leave frame ids at
                    # the diff-drive defaults, so odom and base_link never connect.
                    namespace=name,
                    name=f"{kind}_spawner",
                    arguments=[*controllers, *args],
                    parameters=[sim_time],
                    output="screen",
                )
            )
        return nodes

    joint_spawners = _spawners("joints")
    arm_spawners = _spawners("arms")

    def _nav_nodes():
        nodes = []
        for robot in robots:
            name = robot["name"]
            params = robot["nav"]
            cmd_remap = [("cmd_vel", "cmd_vel_nav"), ("odom", "mobile_base_controller/odom"), *tf_remap]
            odom_remap = [("odom", "mobile_base_controller/odom"), *tf_remap]

            def _nav(package, executable, node_name, remappings, namespace=name, nav_params=params):
                return Node(
                    package=package,
                    executable=executable,
                    name=node_name,
                    namespace=namespace,
                    output="screen",
                    parameters=[nav_params, sim_time],
                    remappings=remappings,
                )

            nodes.extend(
                [
                    _nav("nav2_map_server", "map_server", "map_server", tf_remap),
                    _nav("nav2_controller", "controller_server", "controller_server", cmd_remap),
                    _nav("nav2_planner", "planner_server", "planner_server", tf_remap),
                    _nav("nav2_behaviors", "behavior_server", "behavior_server", cmd_remap),
                    _nav("nav2_bt_navigator", "bt_navigator", "bt_navigator", odom_remap),
                    _nav(
                        "coopfab_twoarm_check",
                        "lifecycle_bringup",
                        f"lifecycle_manager_{name}",
                        [],
                    ),
                ]
            )
        return nodes

    bridges = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        output="screen",
        parameters=[sim_time],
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
            "GZ_PARTITION": "coopfab_shared",
            "GZ_SIM_RESOURCE_PATH": resource_path,
            "GZ_SIM_SYSTEM_PLUGIN_PATH": plugin_path,
        },
    )

    def _rmf(package, executable):
        return ExecuteProcess(
            cmd=[
                "ros2",
                "run",
                package,
                executable,
                "--ros-args",
                "-p",
                "use_sim_time:=true",
            ],
            cwd="/tmp",
            output="screen",
            additional_env={"ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"},
        )

    rmf_nodes = [
        _rmf("rmf_traffic_ros2", "rmf_traffic_schedule"),
        _rmf("rmf_task_ros2", "rmf_task_dispatcher"),
        _rmf("rmf_fleet_adapter", "mutex_group_supervisor"),
    ]
    coordinator = Node(
        package="coopfab_twoarm_check",
        executable="shared_part_coordinator",
        name="shared_part_coordinator",
        output="screen",
        parameters=[sim_time],
        remappings=tf_remap,
    )

    spawn_done = {"base_a": False, "base_b": False}
    joints_done = {"base_a": False, "base_b": False}
    arms_done = {"base_a": False, "base_b": False}

    def _after_spawn(name):
        def _cb(event, _context):
            if event.returncode != 0:
                return []
            spawn_done[name] = True
            if all(spawn_done.values()):
                return joint_spawners
            return []

        return _cb

    def _after_joints(name):
        def _cb(event, _context):
            if event.returncode != 0:
                return []
            joints_done[name] = True
            if all(joints_done.values()):
                return arm_spawners
            return []

        return _cb

    def _after_arms(name):
        def _cb(event, _context):
            if event.returncode != 0:
                return []
            arms_done[name] = True
            if all(arms_done.values()):
                return _nav_nodes()
            return []

        return _cb

    handlers = []
    for robot, spawn, joint, arm in zip(robots, spawns, joint_spawners, arm_spawners):
        handlers.append(RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=_after_spawn(robot["name"]))))
        handlers.append(RegisterEventHandler(OnProcessExit(target_action=joint, on_exit=_after_joints(robot["name"]))))
        handlers.append(RegisterEventHandler(OnProcessExit(target_action=arm, on_exit=_after_arms(robot["name"]))))

    robot_nodes = TimerAction(period=8.0, actions=[*robot_publishers, *spawns])
    early = TimerAction(period=2.0, actions=[*rmf_nodes, coordinator])

    return LaunchDescription(
        [
            SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST"),
            SetEnvironmentVariable("GZ_IP", "127.0.0.1"),
            SetEnvironmentVariable("GZ_PARTITION", "coopfab_shared"),
            SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", resource_path),
            gz_sim,
            bridges,
            early,
            robot_nodes,
            *handlers,
        ]
    )
