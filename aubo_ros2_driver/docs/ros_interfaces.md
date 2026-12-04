# IO、配置与拖动示教

真实硬件启动时，`aubo_control.launch.py` 会自动启动 `aubo_controllers` 包中的 `io_and_status_controller`、`freedrive_mode_controller`，以及驱动包中的 `controller_stopper` 和 `dashboard_client`。其中 `io_and_status_controller` 从 ros2_control state interfaces 读取状态并发布 ROS 话题，发布数组长度由 `AuboHardwareInterface` 实际导出的接口数量决定；IO 写服务使用固定 command payload 接口，默认启用，`pin` 参数直接透传给 SDK。`freedrive_mode_controller` 通过 command interfaces 写入拖动示教命令：

- `/io_control/state`：发布 `aubo_msgs/msg/IoControlState`，包含标准 IO、可配置 IO、末端 IO、末端电压和末端配置状态。
- `/robot_manage/state`：发布 `aubo_msgs/msg/RobotManageState`，包含拖动示教状态、free axes 和 feature。
- `/robot_config/state`：发布 `aubo_msgs/msg/RobotConfigState`，包含 TCP offset、payload 质量和质心。
- `/io_control/*`：提供 IO 写入和末端 IO 配置服务，默认启用；无效 `pin` 会由 SDK 返回错误码，驱动在日志中打印。
- `/robot_config/*`：提供 payload、TCP offset 等配置服务，默认启用。
- `/robot_manage/set_handguide`：提供拖动示教服务。
- `/robot_manage/poweron`、`/robot_manage/startup`、`/robot_manage/poweroff` 等：由 `dashboard_client` 通过 9012 WebSocket JSON-RPC 提供机器人生命周期服务。
- `/freedrive_mode_controller/enable_freedrive_mode`：提供拖动示教 Bool 话题入口。

`/io_control/state`、`/robot_manage/state` 和 `/robot_config/state` 每个控制周期尝试向 `RealtimePublisher` 投递最新快照，实际 DDS 发布由后台线程执行。忙时会跳过旧快照，实际话题频率可能低于 `controller_manager.update_rate`；扩展 RTDE 数据源仍为 50 Hz。

## 状态与 IO 操作

查看当前 IO 状态：

```bash
ros2 topic echo /io_control/state
ros2 topic echo /robot_manage/state
ros2 topic echo /robot_config/state
```

常用写操作示例：

```bash
# 标准数字输出 0 置 ON；output_type: 0=standard, 1=configurable, 2=tool
ros2 service call /io_control/set_digital_output aubo_msgs/srv/SetDigitalOutput \
"{output_type: 0, pin: 0, state: true}"

# 标准模拟输出 0；output_type: 0=standard, 1=tool
ros2 service call /io_control/set_analog_output aubo_msgs/srv/SetAnalogOutput \
"{output_type: 0, pin: 0, state: 0.5}"

# 配置末端电压，常用取值为 0、12、24
ros2 service call /io_control/set_tool_voltage aubo_msgs/srv/SetToolVoltage \
"{domain: 24}"

# 配置末端 IO 方向，input=true 表示输入，input=false 表示输出
ros2 service call /io_control/set_tool_io_input aubo_msgs/srv/SetToolIoInput \
"{pin: 0, input: false}"
```

末端 IO 既可以读写当前信号，也可以配置工作方式。建议按以下顺序配置：

1. 先订阅 `/io_control/state`，确认当前机器人实际返回的 IO 数量和末端能力。
2. 如果末端设备需要供电，先调用 `/io_control/set_tool_voltage` 配置末端电源电压，再通过 `/io_control/state` 确认 `tool_voltage_output_domain`。
3. 对末端数字 IO，先调用 `/io_control/set_tool_io_input` 配置方向。
4. 如果该口作为输入使用，再按需要调用 `/io_control/set_tool_io_config` 配置 `DIGITAL_INPUT_ACTION`。
5. 如果该口作为输出使用，再按需要调用 `/io_control/set_tool_io_config` 配置 `DIGITAL_OUTPUT_RUNSTATE`；需要手动写输出值时，runstate 应配置为 SDK 中的 `None`。之后调用 `/io_control/set_digital_output` 写末端输出。
6. 对末端模拟输入，调用 `/io_control/set_tool_io_config` 配置 `ANALOG_INPUT_DOMAIN`，再读取 `/io_control/state` 中的 `tool_analog_inputs`。
7. 对末端模拟输出，调用 `/io_control/set_tool_io_config` 配置 `ANALOG_OUTPUT_DOMAIN` 和 `ANALOG_OUTPUT_RUNSTATE`，之后调用 `/io_control/set_analog_output` 写末端模拟输出。

`/io_control/set_tool_io_config` 的 `config_type` 取值：

| `config_type` | 含义 |
| --- | --- |
| `0` | `DIGITAL_INPUT_ACTION` |
| `1` | `DIGITAL_OUTPUT_RUNSTATE` |
| `2` | `ANALOG_INPUT_DOMAIN` |
| `3` | `ANALOG_OUTPUT_DOMAIN` |
| `4` | `ANALOG_OUTPUT_RUNSTATE` |

`value` 对应 SDK 的枚举值或 domain 值，请以当前控制器配套 SDK 文档为准。

## 拖动示教

拖动示教由 `freedrive_mode_controller` 控制。需要指定 free axes 或 feature 时，使用 `/robot_manage/set_handguide` 服务。`free_axes` 必须是 5 个 `0/1` 值；SDK 当前文档只将其描述为拖动方向开关，没有公开每个 index 的具体方向命名。`feature` 必须是 6 个值，留空时沿用驱动当前读取到的值。

```bash
# 进入拖动示教；free_axes 或 feature 留空时使用当前值
ros2 service call /robot_manage/set_handguide aubo_msgs/srv/SetHandguide \
"{enable: true, free_axes: [1, 1, 1, 1, 1], feature: [0, 0, 0, 0, 0, 0]}"

# 退出拖动示教
ros2 service call /robot_manage/set_handguide aubo_msgs/srv/SetHandguide \
"{enable: false, free_axes: [], feature: []}"
```

只需要按默认参数进入或退出时，也可以发布 Bool 话题：

```bash
ros2 topic pub --once /freedrive_mode_controller/enable_freedrive_mode \
std_msgs/msg/Bool "{data: true}"

ros2 topic pub --once /freedrive_mode_controller/enable_freedrive_mode \
std_msgs/msg/Bool "{data: false}"
```

进入拖动示教时，`AuboHardwareInterface` 会退出伺服模式，并在拖动示教期间暂停 `servoJoint` / `speedServo` 输出，避免运动控制器重新拉起伺服模式。同时，`controller_stopper` 会在 `/robot_manage/state` 进入拖动示教状态后停用当前 active 的 `position` / `velocity` 运动控制器，并在退出拖动示教后重新激活这些控制器。退出后可以通过 `ros2 control list_controllers -c /controller_manager` 确认 `joint_trajectory_controller` 已恢复 active。

## Payload 和 TCP offset

```bash
ros2 service call /robot_config/set_payload aubo_msgs/srv/SetPayload \
"{mass: 1.2, center_of_gravity: {x: 0.0, y: 0.0, z: 0.05}}"

ros2 service call /robot_config/set_tcp_offset aubo_msgs/srv/SetTcpOffset \
"{tcp_offset: [0, 0, 0.1, 0, 0, 0]}"
```

ros2_control 的 `io_control/get_*`、`io_control/set_*`、`robot_config/*` 和 `robot_manage/*` interface 仍会导出，主要用于控制器集成和底层调试。读状态接口按实际硬件数量导出；写命令接口是固定 payload 语义，例如数字输出使用 `set_digital_output_type`、`set_digital_output_pin`、`set_digital_output_value` 和 `set_digital_output_trigger`，不按 pin 数量导出 command interfaces。

生命周期管理与 JSON-RPC 见 [Dashboard Client](nodes.md#dashboard_client)。
