# 控制频率、伺服与恢复

## 控制频率与伺服周期

这些参数适用于全系列。`auto` 不按型号名切换频率。

| 参数 | 默认值 | 行为 |
| --- | --- | --- |
| `controller_profile` | `auto` | 所有型号沿用控制器 YAML；`es` 显式选 100 Hz，`legacy` 选 200 Hz，`custom` 沿用 YAML |
| `update_rate` | 空 | 显式指定时覆盖 profile，支持 25～500 Hz；这是控制器管理器的目标频率，不是硬实时保证 |
| `servo_period` | `0.01` | SDK `servoJoint` 的执行时间 `t`，单位秒；显式设置 `auto` 时按 `1/update_rate` 计算 |
| `servo_mode` | `1` | 进入的伺服模式；允许传入 SDK 定义的 1～7，柜端实际支持情况需另确认；0 仅供内部退出使用 |

SDK 建议 `t` 与连续调用 `servoJoint` 的间隔一致。修改频率时可显式使用 `servo_period:=auto`，并测量真实调用间隔；不要仅增大 `t` 来掩盖断流。自动配对也会改变 `5*t` 预算，不能消除同步 RPC 的长尾。驱动校验 `t` 为 0.002～0.02 秒且控制周期小于 `5*t`，因此部分低频与自动配对组合会被拒绝。

启动脚本在临时 YAML 中重写 `controller_manager` 节点专属的 `update_rate`，避免通配符参数不能覆盖原配置的问题。启动后检查日志中的目标频率和 `Cyclic timing`，也可查询：

```bash
ros2 param get /controller_manager update_rate
```

实时路径：

- 辅助控制器依次加载，运动控制器最后激活；前置 spawner 失败则结束启动。
- IO、robot_manage、robot_config 状态通过 `RealtimePublisher.tryPublish` 交给后台线程发布，复用消息缓存；发布忙时跳过旧快照。
- 运动周期内不逐次查询伺服模式，队列满时不循环休眠重试；保留返回码时间预算和故障锁存。
- 关节/模式 RTDE 为 200 Hz，TCP、IO、payload 等扩展状态为 50 Hz；这与控制器管理器的目标频率是不同设置。
- 真实 IO / 配置命令仍同步执行，SDK 单次 RPC 仍可能阻塞。

工程验收区分两层：

| 判据 | 用途 |
| --- | --- |
| `strict` | 要求观测窗口内零超周期、零队列满，用于比较周期确定性 |
| `runtime` | 允许少量超周期及暂时返回 2/3，重点检查 Servo 连续、无故障/运行期自动退出、反馈完整，并验证所请求轨迹成功 |

`5*t` 不退出是运行底线，不能单独证明轨迹跟踪合格。队列满不表示新目标被接受，仍需同时检查返回码、指令间隔和轨迹误差。上述判据不会关闭警告、放宽轨迹容差或取消故障保护。伺服模式取值见下文“伺服模式参数”。

现场数据见 [ES 控制柜与频率验收](es_cabinet.md)和 [A3_L 控制频率与伺服验收](a3_servo_benchmarks.md)。

## 伺服模式参数

驱动在运动控制器下发 `position` 关节目标时进入 SDK 伺服运动模式，用于持续执行 `servoJoint` 控制；运动控制器停止后会退出伺服模式。本驱动使用 `MotionControl.setServoModeSelect()` / `getServoModeSelect()` 进入和确认伺服模式，不再使用旧的 `setServoMode(true/false)` 接口。

`aubo_control.launch.py` 将 `servo_mode` 写入硬件参数，默认值为 `1`。模式 1 和 5 的实机记录见上文。

`common_interface` 中定义的取值如下：

| `servo_mode` | 含义 |
| --- | --- |
| `0` | 退出伺服模式，仅供驱动内部停用使用；不能作为活动启动模式 |
| `1` | 截断式规划伺服模式，默认进入模式 |
| `2` | 透传模式，直接下发 |
| `3` | 透传模式，缓存下发 |
| `4` | SDK 定义的 1 ms 缓存透传模式；需确认柜端支持，不代表 ROS/RPC 可稳定 1000 Hz |
| `5` | 规划伺服模式 |
| `6` | 截断式规划伺服模式，可以叠加 SDK `ForceControl` 力控 |
| `7` | 规划伺服模式，可以叠加 SDK `ForceControl` 力控 |

本驱动默认使用已验证的模式 1。模式 1 更新目标和规划路线，不保证经过旧目标；模式 5 要求经过所有目标点，因此排队和轨迹时序可能不同。2/3 的直接或缓存透传改变了客户端与柜端的职责，6/7 还涉及力控；不能只为减少队列满而切换模式。

- SDK 建议 `servoJoint` 的 `t` 与实际下发间隔一致，可显式使用 `servo_period:=auto` 配对目标频率，再检查真实调用时序。
- 当前 ros2_control 写循环每周期最多尝试一次；返回 2/3 时不会忙等或重放旧点，而由时间预算和后续新目标处理。
- 若离线任务必须经过每个目标点，应在控制循环之外处理重采样、限速和队列，不能把无限重试移入实时 `write()`。
- 比较频率时必须固定模式；换模式后，调用间隔、队列行为、超时语义和轨迹误差都需要重新验证。

不同控制器和 SDK 版本对模式支持可能存在差异，实际可用取值请以当前控制器配套 SDK 文档为准。

当前运动命令链路支持 `position` command interface。`velocity` 仅保留接口占位，`speedServo()` 后端尚未实现；调用时仅提示一次不支持，不发送速度命令、不锁存硬件故障，也不代表速度控制成功。当前不可用于真机速度控制。

## 碰撞或安全暂停后的 ROS 恢复

2026-11-02 已在 ES3 真机验证：保持 ROS 驱动运行，碰撞中断后由操作者完成手动上电、启动及必要的安全状态恢复，驱动会自动重新进入原配置的 Servo 模式，随后可提交新轨迹继续运动。该流程无需 `Ctrl+C` 重启驱动，也无需手动 switch mode 切换 Servo。现场记录见 [ES3 碰撞后恢复验证](es_cabinet.md#碰撞后手动恢复与-ros-自动重入-servo2026-11-02)。

操作顺序：

1. 碰撞或安全状态变化后，保留 ROS 驱动进程。当前轨迹被中止，MoveIt/action 返回 `ABORTED`。
2. 在控制柜或示教器上按现场流程解除相应安全状态；若机器人已断电，手动上电并启动、松刹车，直到进入 `Running`，且安全状态为 `Normal` 或 `ReducedMode`。仅完成上电、仍处于 `PowerOn` 或 `Idle` 时不会恢复 Servo。
3. 等待驱动获得新鲜 RTDE 反馈并打印以下恢复日志；`servo_mode:=1` 时应看到 `Servo mode select 1 enabled.`，其他模式按原配置恢复。
4. 重新规划或提交新轨迹。碰撞前已中止的旧轨迹不会续跑。

```text
Robot returned to motion-ready state. Servo mode will be entered again on the next motion command.
Servo mode select 1 enabled.
```

ROS 控制循环按 `read → controller update → write` 执行：硬件接口读取 RTDE 状态，通过 `motion_status/execution_state` 暴露就绪、暂停或锁存故障；`AuboJointTrajectoryController` 在暂停/故障时先中止当前 action，避免继续报告成功；硬件 `write()` 在未就绪时暂停发送运动命令。SDK 207～212 的安全状态拒绝也会触发暂停，并等待拒绝之后的新反馈，覆盖 RPC 返回值早于 RTDE 状态更新的情况。

当运行模式、安全状态和反馈均满足条件，且位置控制器仍激活时，`write()` 将位置命令同步到当前关节反馈、清零速度命令，再调用 `setServoModeSelect(servo_mode)` 重建会话并保持当前位置；该过程无需等待用户提交新轨迹才开始。驱动不会替操作者上电、清除柜端故障或解除保护停。

上述流程适用于安全暂停且 SDK 通信仍可用的情况。如果日志出现 `Servo fault latched`，持续通信/Servo 故障已被锁存，单独上电或 switch mode 不能清除它，需要恢复硬件生命周期或重启驱动。若位置控制器已被外部停用，则需先重新激活该控制器。

## 反馈超时与会话恢复

位置控制反馈超过 100 ms 时暂停，持续缺失至少 1 s 才锁存通信故障；短时反馈超时、会话拒绝（-13）及调用间隔或 RPC 耗时达到 5*t 时暂停并重建会话，不重发旧目标。SDK 返回 207～212（保护停、急停、运行或安全模式不满足）也按安全状态暂停处理，等待拒绝之后的新鲜 Running/Normal（或 ReducedMode）反馈，不因缓存的就绪状态立即重发。驱动不会自动解除保护停、清除柜端故障、上电或松刹车。会话重建或 RPC 异常在 1 秒内未获得一次及时成功的 servoJoint 回复，或 servoJoint 错误预算耗尽时仍锁存故障，需要显式停用/激活硬件恢复。

## 轨迹执行与回归测试

默认 `joint_trajectory_controller` 使用 `aubo_controllers/AuboJointTrajectoryController`，在 Jazzy 标准 JTC 上增加 `motion_status/execution_state` 状态接口（0=就绪，1=暂停，2=锁存故障）。安全暂停、反馈不可用或硬件故障会使当前 FollowJointTrajectory action 返回 `ABORTED` 和非零错误码，不会报告轨迹成功；恢复后须提交新轨迹，旧目标不自动续跑。硬件错误状态在 SDK 清理后仍保留。自定义控制器 YAML 也需选择上述插件；若仍使用标准 JTC，则没有这项状态联动。

默认六轴目标位置容差为 0.01 rad，停止速度容差为 0.02 rad/s，轨迹结束后最多等待 0.5 秒到位。位置未到目标时不能只因轨迹时间结束而判为成功；真机跟踪精度仍需现场验收。

纯 mock 回归可执行（启动独立 ROS domain 的 mock 驱动，通过 mock GPIO 注入暂停/故障，不连接 SDK）：

```bash
python3 src/aubo_ros2_driver/aubo_ros2_driver/test/check_mock_motion_actions.py
```
