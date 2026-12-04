import os
from pathlib import Path

from aubo_ros2_driver.robot_description import A3_MODELS, a3_model_path, a3_control_description
from aubo_ros2_driver.rviz_view import mount_view, mount_view_argument
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
import yaml


def _rviz_environment(environment, display_override):
    display = display_override or environment.get("DISPLAY")
    if not display and Path("/tmp/.X11-unix/X0").is_socket():
        display = ":0"
    if not display:
        return None

    rviz_env = {"DISPLAY": display}
    if display.startswith(":"):
        runtime_dir = Path(environment.get("XDG_RUNTIME_DIR") or f"/run/user/{os.getuid()}")
        if runtime_dir.is_dir():
            rviz_env["XDG_RUNTIME_DIR"] = str(runtime_dir)
        xauthority = environment.get("XAUTHORITY")
        if not xauthority or not Path(xauthority).is_file():
            for candidate in (runtime_dir / "gdm" / "Xauthority", Path.home() / ".Xauthority"):
                if candidate.is_file() and os.access(candidate, os.R_OK):
                    rviz_env["XAUTHORITY"] = str(candidate)
                    break
    return rviz_env


def _ensure_description_xacro(description_share: str, aubo_type: str) -> None:
    urdf_dir = Path(description_share) / "urdf"
    target = urdf_dir / f"{aubo_type}.urdf.xacro"
    source = urdf_dir / f"{aubo_type}.urdf"

    if aubo_type.endswith("_calibrated") and not source.is_file():
        raise FileNotFoundError(f"Calibrated URDF missing: {source}. Generate it and rebuild aubo_description first.")

    if target.exists() and (not source.exists() or target.stat().st_mtime >= source.stat().st_mtime):
        return

    if not source.exists():
        raise FileNotFoundError(
            f"Missing both '{target.name}' and fallback source '{source.name}' in {urdf_dir}"
        )

    lines = source.read_text(encoding="utf-8").splitlines(keepends=True)
    if len(lines) >= 2 and "xmlns:xacro" not in lines[1]:
        lines[1] = lines[1].replace(">", ' xmlns:xacro="http://wiki.ros.org/xacro">', 1)
    lines = [line for line in lines if "<property" not in line]
    target.write_text("".join(lines), encoding="utf-8")


def launch_setup(context, *args, **kwargs):
    del args
    del kwargs

    description_package = (
        LaunchConfiguration("support_package").perform(context)
        or LaunchConfiguration("description_package").perform(context)
    )
    moveit_config_package = LaunchConfiguration("moveit_config_package").perform(
        context
    )
    description_file = (
        LaunchConfiguration("robot_xacro_file").perform(context)
        or LaunchConfiguration("description_file").perform(context)
    )
    aubo_type = LaunchConfiguration("aubo_type").perform(context)
    tcp_tool_offset_max_m = float(LaunchConfiguration("tcp_tool_offset_max_m").perform(context))
    if not 0.0 <= tcp_tool_offset_max_m <= 0.10:
        raise ValueError("tcp_tool_offset_max_m must be between 0 and 0.10")
    use_calibrated = LaunchConfiguration("use_calibrated").perform(context).lower()
    if use_calibrated not in ("true", "false"):
        raise ValueError("use_calibrated must be true or false")
    is_a3 = aubo_type in A3_MODELS
    if use_calibrated == "true":
        if is_a3:
            raise ValueError("use_calibrated is not supported for the bundled A3 models")
        aubo_type += "_calibrated"
    moveit_config_file = LaunchConfiguration("moveit_config_file").perform(context)
    moveit_share = get_package_share_directory(moveit_config_package)
    config_dir = Path(moveit_share) / "config"
    semantic_path = Path(moveit_config_file or "aubo_robot.srdf")
    if semantic_path.parent == Path("."):
        semantic_path = config_dir / semantic_path
    else:
        semantic_path = Path(moveit_share) / semantic_path
    if is_a3:
        robot_path = a3_model_path(aubo_type, "urdf")
        if not moveit_config_file:
            semantic_path = a3_model_path(aubo_type, "srdf")
    else:
        description_share = get_package_share_directory(description_package)
        _ensure_description_xacro(description_share, aubo_type)
        robot_path = Path(description_share) / "urdf" / "xacro" / "inc" / description_file

    moveit_config = (
        MoveItConfigsBuilder("aubo", package_name=moveit_config_package)
        .robot_description(
            file_path=robot_path,
            mappings={
                "aubo_type": aubo_type,
            },
        )
        .robot_description_semantic(file_path=semantic_path)
        .robot_description_kinematics(
            file_path=os.path.join(moveit_share, "config", "kinematics.yaml")
        )
        .joint_limits(
            file_path=config_dir / ("joint_limits_a3.yaml" if is_a3 else "joint_limits.yaml")
        )
        .planning_pipelines(default_planning_pipeline="ompl", pipelines=["ompl"])
        .trajectory_execution(
            file_path=os.path.join(moveit_share, "config", "moveit_controllers.yaml"),
            moveit_manage_controllers=False,
        )
        .planning_scene_monitor(
            publish_planning_scene=True,
            publish_geometry_updates=True,
            publish_state_updates=True,
            publish_transforms_updates=True,
            publish_robot_description=False,
            publish_robot_description_semantic=True,
        )
        .to_moveit_configs()
    )

    with (config_dir / "moveit_controllers.yaml").open(encoding="utf-8") as controllers_file:
        moveit_simple_controller_manager = yaml.safe_load(controllers_file)
    if is_a3:
        _, joints = a3_control_description(aubo_type)
        moveit_simple_controller_manager["joint_trajectory_controller"]["joints"] = joints
        if LaunchConfiguration("tcp_speed_limit_enabled").perform(context) == "true":
            adapters = moveit_config.planning_pipelines["ompl"]["response_adapters"]
            time_parameterization = "default_planning_response_adapters/AddTimeOptimalParameterization"
            adapters.insert(adapters.index(time_parameterization) + 1,
                            "aubo_moveit_config/LimitA3TcpSpeed")
        else:
            get_logger("aubo_moveit").warning("A3 TCP retiming disabled by tcp_speed_limit_enabled.")

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {
                "tcp_tool_offset_max_m": tcp_tool_offset_max_m,
                "moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager",
                "moveit_simple_controller_manager": moveit_simple_controller_manager,
                "planning_scene_monitor_options": {
                    "name": "planning_scene_monitor",
                    "robot_description": "robot_description",
                    "joint_state_topic": "/joint_states",
                    "attached_collision_object_topic": "/move_group/planning_scene_monitor",
                    "publish_planning_scene_topic": "/move_group/publish_planning_scene",
                    "monitored_planning_scene_topic": "/monitored_planning_scene",
                    "wait_for_initial_state_timeout": 10.0,
                },
            },
        ],
    )

    if not IfCondition(LaunchConfiguration("launch_rviz")).evaluate(context):
        return [move_group_node]

    rviz_env = _rviz_environment(
        context.environment, LaunchConfiguration("rviz_display").perform(context))
    if rviz_env is None:
        get_logger("aubo_moveit").warning(
            "RViz needs an X11 display. Use SSH X11 forwarding or set rviz_display."
        )
        return [move_group_node]

    rviz_config, view_actions = mount_view(context, aubo_type, config_dir)
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        additional_env=rviz_env,
        arguments=["-d", str(rviz_config)],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
            moveit_config.planning_pipelines,
        ],
    )

    return [move_group_node, *view_actions, rviz_node]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "description_package",
                default_value="aubo_description",
                description="Package that provides the robot xacro.",
            ),
            DeclareLaunchArgument("support_package", default_value="",
                                  description="Alias for description_package."),
            DeclareLaunchArgument("robot_xacro_file", default_value="",
                                  description="Alias for description_file."),
            DeclareLaunchArgument(
                "moveit_config_package",
                default_value="aubo_moveit_config",
                description="Package that provides MoveIt config files.",
            ),
            DeclareLaunchArgument(
                "description_file",
                default_value="aubo_ros2.xacro",
                description="Robot description xacro file name.",
            ),
            DeclareLaunchArgument(
                "use_calibrated", default_value="false",
                description="Load the calibrated URDF; fail if missing.",
            ),
            DeclareLaunchArgument(
                "aubo_type",
                default_value="aubo_i5",
                description="Robot model to pass into the description xacro.",
            ),
            DeclareLaunchArgument(
                "moveit_config_file",
                default_value="",
                description="Optional SRDF path relative to the MoveIt config package. Empty uses the generic aubo_robot.srdf.",
            ),
            DeclareLaunchArgument(
                "launch_rviz",
                default_value="true",
                description="Launch RViz together with move_group.",
            ),
            DeclareLaunchArgument(
                "tcp_speed_limit_enabled", default_value="true", choices=["true", "false"],
                description="Enable A3 TCP speed retiming in MoveIt.",
            ),
            DeclareLaunchArgument(
                "tcp_tool_offset_max_m", default_value="0.10",
                description="Maximum A3 flange-to-TCP translation from 0 to 0.10 metres.",
            ),
            DeclareLaunchArgument(
                "rviz_display", default_value="",
                description="RViz X11 display. Empty uses DISPLAY, then the local :0 desktop.",
            ),
            mount_view_argument(),
            OpaqueFunction(function=launch_setup),
        ]
    )
