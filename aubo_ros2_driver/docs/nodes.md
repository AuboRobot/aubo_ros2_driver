# 驱动节点

| 可执行程序 | 启动入口 | 用途 |
| --- | --- | --- |
| `aubo_ros2_control_node` | `aubo_control.launch.py` | 运行 `controller_manager`，加载实机或 mock 硬件和控制器 |
| `controller_stopper` | `aubo_control.launch.py` 的实机控制模式 | 按机器人状态激活硬件，协调拖动示教期间的控制器启停 |
| `dashboard_client` | 随实机控制模式启动，或单独运行 `dashboard_client.launch.py` | 生命周期服务与 JSON-RPC 查询 |
| `aubo_command_node` | `aubo_command.launch.py` | 通过 SDK 接收独立的 Topic 命令 |
| `a3_preset_cycle` | `ros2 run aubo_ros2_driver a3_preset_cycle` | 循环执行 A3_L 的 SRDF 预设姿态 |
| `robot_state_helper` | 预留可执行程序 | 保留状态编排入口 |

## aubo_ros2_control_node

标准入口为 `aubo_control.launch.py`。实机使用 `AuboHardwareInterface`，`use_fake_hardware:=true` 使用 `mock_components/GenericSystem`。实机传入 `read_only:=true` 时保持硬件未激活，仅启动状态发布所需组件。启动示例见[仓库首页](../../README.md#快速启动aubo_i5)，伺服参数见[控制频率、伺服与恢复](control.md)。

## controller_stopper

实机控制模式下，launch 启用 `auto_activate_hardware`。节点通过 Dashboard 的 `/jsonrpc_service` 查询机器人运行模式，达到 `Running` 后请求 `controller_manager` 激活硬件和配置的控制器。节点还订阅 `/robot_manage/state`，进入拖动示教时停用活动的运动控制器，退出后恢复。可用 `ros2 control list_hardware_components` 和 `ros2 control list_controllers` 检查状态。

## a3_preset_cycle

使用方法、姿态顺序和测试条件见 [A3_L 预设姿态循环测试](a3.md#a3_l-预设姿态循环测试)。

## robot_state_helper

预留节点声明 `robot_ip` 和 `controller_manager_name` 参数，启动后仅保留节点和日志入口。查询实际状态请使用 [IO 和状态接口](ros_interfaces.md)。

## dashboard_client

`dashboard_client` 默认连接机器人 WebSocket 端口 `9012`，提供 `/robot_manage/*`
生命周期服务，同时保留 `/jsonrpc_service` 作为调试和高级排查的 JSON-RPC 透传入口。
常规 IO、拖动示教、Payload、TCP offset 等用户能力优先使用[驱动提供的 ROS 话题和服务](ros_interfaces.md)；
这些能力会通过 ros2_control controller 与驱动协同，避免绕过运动控制链路。

```bash
source install/setup.bash
ros2 launch aubo_ros2_driver dashboard_client.launch.py robot_ip:=192.168.3.100 port:=9012 log_level:=info
```

独立启动时，`robot` 默认为 `rob1`，可按控制柜实际名称指定。驱动 launch 附带的实例会读取 `dashboard_robot` 或驱动选择的机器人。

### 生命周期服务


```bash
# 上电
ros2 service call /robot_manage/poweron std_srvs/srv/Trigger {}

# 启动
ros2 service call /robot_manage/startup std_srvs/srv/Trigger {}

# 断电
ros2 service call /robot_manage/poweroff std_srvs/srv/Trigger {}

# 松开/锁定刹车
ros2 service call /robot_manage/release_robot_brake std_srvs/srv/Trigger {}
ros2 service call /robot_manage/lock_robot_brake std_srvs/srv/Trigger {}

# 解除保护停
ros2 service call /robot_manage/unlock_protective_stop std_srvs/srv/Trigger {}
```

### JSON-RPC 查询示例

```bash
source install/setup.bash
ros2 service call /jsonrpc_service aubo_msgs/srv/JsonRpc \
"{cls: 'RobotState', func: 'getTcpPose', params: '[]'}"
```

### 响应示例

```bash
requester: making request: aubo_msgs.srv.JsonRpc_Request(cls='RobotState', func='getTcpPose', params='[]')

response:
aubo_msgs.srv.JsonRpc_Response(result='[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]', error='None')
```

### 异常响应示例（输入错误类 `RobotStat`）

```bash
requester: making request: aubo_msgs.srv.JsonRpc_Request(cls='RobotStat', func='getTcpPose', params='[]')

response:
aubo_msgs.srv.JsonRpc_Response(result='None', error='{"code": -32601, "message": "method not found: rob1.RobotStat.getTcpPose"}')
```

## aubo_command_node

该节点直接通过 AUBO SDK 控制机械臂，不使用 ros2_control 硬件插件。不要同时启动其他会控制同一机械臂的驱动。

```bash
source install/setup.bash
ros2 launch aubo_ros2_driver aubo_command.launch.py robot_ip:=192.168.3.100
```

常用参数包括 `robot_name`（留空选 RPC 返回的第一台机器人）、`base_frame`（默认 `base_link`）、`mode_timeout_seconds`（默认 60）和 `motion_timeout_seconds`（默认 180）。

命令 Topic：

- `/aubo/power_command` (`aubo_msgs/msg/AuboPowerCommand`)：`power_on=true` 上电并启动，`false` 下电。
- `/aubo/joint_move` (`aubo_msgs/msg/AuboJointMove`)：六轴关节目标，角度使用弧度，速度使用 rad/s，加速度使用 rad/s^2。
- `/aubo/linear_move` (`aubo_msgs/msg/AuboLinearMove`)：目标 `PoseStamped`，必须使用配置的 `base_frame`（默认 `base_link`）；位置单位米，速度/加速度单位 m/s、m/s^2。

### 上下电

上电命令按当前模式处理，等待上限为 `mode_timeout_seconds`：已经 Running 则跳过；正在下电则先等到 PowerOff、Idle 或 Running；只有 PowerOff 才调用 `poweron`（返回码 0 或 `AUBO_BUSY` 都算接受）；刹车松开中则等待 Running；其余已上电状态跳过 `poweron`，需要时再 `startup` 直到 Running。无控制器、急停或故障会直接失败：

```bash
ros2 topic pub --once /aubo/power_command aubo_msgs/msg/AuboPowerCommand \
"{command_id: 'power-on-001', power_on: true}"
```

下电命令：

```bash
ros2 topic pub --once /aubo/power_command aubo_msgs/msg/AuboPowerCommand \
"{command_id: 'power-off-001', power_on: false}"
```

### 关节运动

先确认机械臂处于可运动状态，并根据机器人型号、当前姿态和工作空间设置安全的六轴目标。以下仅为消息格式示例；位置单位为弧度：

```bash
ros2 topic pub --once /aubo/joint_move aubo_msgs/msg/AuboJointMove \
"{command_id: 'joint-001', positions: [0.0, -0.2, 0.3, 0.0, 0.2, 0.0], max_velocity: 0.2, max_acceleration: 0.4}"
```

### 直线运动

目标位姿以 `base_frame` 为参考坐标系，默认是 `base_link`。位置单位为米，方向使用四元数；速度单位为 m/s，加速度单位为 m/s^2，混合半径单位为米。下面的位姿只展示消息格式，使用前要确认目标在机械臂可达且无碰撞的工作空间内：

```bash
ros2 topic pub --once /aubo/linear_move aubo_msgs/msg/AuboLinearMove \
"{command_id: 'linear-001', target: {header: {frame_id: 'base_link'}, pose: {position: {x: 0.30, y: 0.0, z: 0.30}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}, speed: 0.05, acceleration: 0.1, blend_radius: 0.0}"
```

### 查看执行结果

在另一个终端订阅状态 Topic：

```bash
ros2 topic echo /aubo/command_status
```

每条命令的 `command_id` 必须非空，建议每次请求使用唯一值。状态包括 `accepted`、`running`、`succeeded`、`failed` 和 `rejected`。节点一次只接收一条命令执行；正在执行时发布的新命令会以 `rejected` 状态返回。若收到 `failed` 或 `rejected`，请检查状态消息的 `message` 字段及节点日志。

该节点直接通过 AUBO SDK 控制机器人。不要同时启动其他会控制同一机械臂的驱动。上电/下电 Topic 不是急停接口；急停必须使用机器人控制柜或安全系统提供的硬件安全功能。
