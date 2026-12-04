# aubo_controllers

该包为 ros2_control 提供控制器插件。默认实例名和插件配置见[驱动控制器 YAML](../aubo_ros2_driver/config/aubo_controllers.yaml)。

| 实例 | 插件 | 用途 |
| --- | --- | --- |
| `joint_trajectory_controller` | `aubo_controllers/AuboJointTrajectoryController` | 执行 FollowJointTrajectory。通过 `motion_status/execution_state` 接收可运动、暂停或锁存故障状态，并在暂停或故障时中止当前目标 |
| `io_and_status_controller` | `aubo_controllers/AuboIoStatusController` | 发布 IO、机器人管理与配置状态，提供 IO 和配置服务 |
| `freedrive_mode_controller` | `aubo_controllers/FreedriveModeController` | 通过 ros2_control 命令接口转发拖动示教请求 |

实机和 mock 都通过驱动的 `aubo_control.launch.py` 加载轨迹控制器。IO 和拖动示教控制器随实机驱动启动，实机状态和命令由驱动硬件接口与控制柜交换。操作示例与状态说明见 [IO、配置与拖动示教](../aubo_ros2_driver/docs/ros_interfaces.md)和[轨迹执行与回归测试](../aubo_ros2_driver/docs/control.md#轨迹执行与回归测试)。
