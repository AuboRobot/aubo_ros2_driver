from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def mount_view_argument():
    return DeclareLaunchArgument(
        "rviz_mount_view", default_value="auto", choices=["auto", "native"],
        description="Use the A3 model's side-mounted view or the native base view.",
    )


def mount_view(context, aubo_type, config_dir):
    if LaunchConfiguration("rviz_mount_view").perform(context) == "native":
        return config_dir / "moveit.rviz", []

    if aubo_type in ("aubo_A3", "aubo_A3_L"):
        side, quaternion = "left", ("0.5", "0.5", "0.5", "0.5")
    elif aubo_type == "aubo_A3_R":
        side, quaternion = "right", ("-0.5", "0.5", "-0.5", "0.5")
    else:
        return config_dir / "moveit.rviz", []

    # In the display frame +X is forward, +Y is left and +Z is up.
    # The mount's +Z points outward on each side, and its +X points up.
    view_frame = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name=f"a3_{side}_rviz_frame",
        arguments=[
            "--frame-id", "world", "--child-frame-id", f"a3_{side}_view",
            "--qx", quaternion[0], "--qy", quaternion[1],
            "--qz", quaternion[2], "--qw", quaternion[3],
        ],
    )
    return config_dir / f"aubo_A3_{side}.rviz", [view_frame]
