# aubo_msgs

`aubo_msgs` 为遨博（AUBO）机械臂的 ROS 2 驱动提供消息和服务类型。驱动节点与控制器使用这些类型发布状态、接收命令和配置机器人。

| 用途 | 主要接口 |
| --- | --- |
| IO 状态 | `IoControlState`，包含标准、可配置和末端 IO，以及末端电压和按键状态 |
| 机器人状态 | `RobotManageState` 提供拖动示教状态，`RobotConfigState` 提供 TCP 偏置、负载质量和质心 |
| IO 与示教配置 | `SetDigitalOutput`、`SetAnalogOutput`、`SetToolVoltage`、`SetToolIoInput`、`SetToolIoConfig`、`SetHandguide` |
| 工具和负载 | `SetTcpOffset`、`SetPayload` |
| 独立命令节点 | `AuboPowerCommand`、`AuboJointMove`（六轴）、`AuboLinearMove` 和 `AuboCommandStatus` |
| Dashboard 调试 | `JsonRpc`，由驱动的 `dashboard_client` 提供透传服务 |

完整定义见 [msg/](msg/) 和 [srv/](srv/)。话题、服务名称及调用方式见[驱动 ROS 接口](../aubo_ros2_driver/docs/ros_interfaces.md)和[驱动节点](../aubo_ros2_driver/docs/nodes.md)。

`IOStates`（含 `Analog` 和 `Digital`）、`MasterboardDataMsg`、`RobotModeDataMsg`、`RobotStateRTMsg`、`ToolDataMsg`、`SetIO` 和 `SetSpeedSliderFraction` 属于兼容类型。接入当前驱动时，使用上表中驱动节点和控制器实际提供的接口。

```bash
ros2 interface show aubo_msgs/msg/IoControlState
ros2 interface show aubo_msgs/srv/SetHandguide
```

许可证见 [LICENSE](LICENSE)。
