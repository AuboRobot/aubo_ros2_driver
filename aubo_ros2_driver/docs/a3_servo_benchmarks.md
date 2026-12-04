# A3_L 控制频率与伺服验收

记录日期为 2026-12-03。各档结果对应这台 Thor 上的 `rob1` / `aubo_A3_L`（ARCS `5.0.0-alpha.31`，本机 `127.0.0.1`，`cycle_time = 0.001`）需区分**原地保持接收上限**与**连续轨迹执行频率**：

- **原地保持扫频上限（`servo_mode=1`）**：零队列满最高下发为 **190 Hz**，再提高调用频率不会让柜端多接收目标。
- **连续轨迹验收频率（`servo_mode=1`）**：**100 Hz**（`update_rate:=100 servo_period:=auto`）。ARCS `5.0.0-alpha.31` 在 `servo_mode=1` 下，每次调用 `ARAL::plan::TrajectoryPlan::updateMotion()` 都会按固定 `0.010 s`（10 个 1 ms 插补点）向输出缓存追加轨迹；原地保持（`dq = 0`）会反复进入 `IDLE` 不堆积缓存，但 `190 Hz`（`5.263 ms` 周期）连续运动时每周期向缓存压入 `10 ms` 轨迹、EtherCAT 仅消费 `5.263 ms`，会把整段轨迹线性拉慢约 `2.07x`（实测 `salute` 超时 abort 时缓存积压达 `1929` 点 / `1.929 s`）。`100 Hz`（`10 ms` 周期）与该 10 ms 步进 1:1 匹配，无队列堆积。
- **连续轨迹验收频率（`servo_mode=5`）**：零队列满最高实测档为 **175 Hz**（`update_rate:=175 servo_period:=auto servo_mode:=5`，连续 4 轮 13/13 段零 `result=2`）；**180 / 185 Hz** 虽能跑完但出现队列满（`result=2`），**190 Hz** 在高速段因队列满叠加导致实测 TCP 速度超限并触发保护锁存。工程留余量可选 **150～170 Hz**。

## 模式 1 原地保持与 RTDE 反馈频率

使用 `pyaubo_sdk` 0.28.0 在当前关节角做原地保持。伺服模式 1，`t=1/Hz`，`lookahead_time=0.1`，`gain=200`，每档 8 秒。关节漂移不超过 0.0002 rad，结束后伺服已退出且机器人静止。成功的 `servoJoint` 在 195 Hz 及以上停在约 **193 Hz**，多出来的调用返回 2（队列满）。

| 调用 Hz | 8 秒成功 | 队列满 | 实际接收 Hz |
| --- | ---: | ---: | ---: |
| 160 | 1281 | 0 | 160.1 |
| 180 | 1441 | 0 | 180.1 |
| 190 | 1521 | 0 | 190.1 |
| 195 | 1546 | 15 | 193.2 |
| 200 | 1546 | 55 | 193.3 |
| 250 | 1547 | 454 | 193.4 |
| 333 | 1545 | 1120 | 193.1 |
| 400 | 1546 | 1655 | 193.3 |
| 500 | 1543 | 2456 | 192.9 |

零队列满的最高一档是 190 Hz。200 Hz 大约 3% 的调用被拒绝。250 Hz 到 500 Hz 的成功次数没有增加。

关节 RTDE `R1_actual_q` 请求 200 Hz 时实际约 199.5 Hz；请求 250 Hz 和 500 Hz 时实际仍约 200 Hz。反馈频率不能靠把 `setTopic` 写成更高值来提高。驱动里的关节 RTDE 保持 200 Hz，TCP / IO 仍为 50 Hz。

## 模式 1 连续轨迹验收

控制器 YAML 默认仍是 200 Hz，这台 A3 在 `servo_mode=1` 下启动连续轨迹控制时显式使用 **100 Hz**：

```bash
ros2 launch aubo_ros2_driver aubo_control.launch.py \
  aubo_type:=aubo_A3_L robot_ip:=127.0.0.1 robot_name:=rob1 \
  use_fake_hardware:=false launch_rviz:=false \
  update_rate:=100 servo_period:=auto \
  tcp_speed_limit_enabled:=true tcp_tool_offset_max_m:=0.0
```

实测日志为 `nominal_period_ms=10.000 servo_t_ms=10.000 watchdog_ms=50.000`，控制线程 `SCHED_FIFO` 优先级 50，`A3 TCP servo guard`（`1.90 m/s`）与 `A3 TCP trajectory guard`（`1.90 m/s`）均启用，伺服模式 `1`。运行 `ros2 run aubo_ros2_driver a3_preset_cycle --ros-args -p cycles:=2` 验收通过：

- **完成度**：初始回零 + 2 轮 `salute → handshake → zero` 共 **7/7 段全部 `Goal reached, success!`**，完成 `Completed SRDF cycle 1` 与 `Completed SRDF cycle 2`。
- **各段到位时间（相对规划时长延迟）**：初始 `zero` `1.213 s → 1.251 s`（`+38 ms`）；第 1/2 轮 `salute` `2.068 s → 2.102 / 2.101 s`（`+34 / +33 ms`，planned TCP upper bound `1.800 m/s`）；第 1/2 轮 `handshake` `1.314 s → 1.401 / 1.401 s`（`+87 / +87 ms`）；第 1/2 轮 `zero` `1.233 s → 1.301 / 1.303 s`（`+68 / +70 ms`）。
- **驱动与柜端零异常**：ROS 控制节点日志零 WARN / 零 ERROR；ARCS 柜端日志在运行窗口内共记录 `2100/2100` 次 `servoJoint` 返回 `0`，无 `addLineVel -45004`（Ruckig 时间同步失败）、无队列满、无超速保护或伺服退出。

## 模式 5 连续轨迹验收

以 175 Hz 档为例。

```bash
ros2 launch aubo_ros2_driver aubo_control.launch.py \
  aubo_type:=aubo_A3_L robot_ip:=127.0.0.1 robot_name:=rob1 \
  use_fake_hardware:=false launch_rviz:=false \
  update_rate:=175 servo_period:=auto servo_mode:=5 \
  tcp_speed_limit_enabled:=true tcp_tool_offset_max_m:=0.0
```

同配置（`SCHED_FIFO` 优先级 50、`A3 TCP servo guard` 与 `A3 TCP trajectory guard` 均为 `1.90 m/s`、`Servo mode select 5 enabled.`）下运行 `ros2 run aubo_ros2_driver a3_preset_cycle --ros-args -p cycles:=N` 的分档实测结果如下：

| `update_rate` (Hz) | `t` (ms) | `watchdog` (ms) | 轮数 | 目标完成 | 驱动日志异常 / `servoJoint result=2` | 判据结论 |
| ---: | ---: | ---: | ---: | ---: | --- | --- |
| 100 | 10.000 | 50.000 | 2 | 7/7 | 0（零 WARN/ERROR） | 通过（`strict`） |
| 150 | 6.667 | 33.333 | 2 | 7/7 | 0（零 WARN/ERROR） | 通过（`strict`） |
| 170 | 5.882 | 29.412 | 2 | 7/7 | 0（零 WARN/ERROR） | 通过（`strict`） |
| **175** | **5.714** | **28.571** | **4** | **13/13** | **0（零 WARN/ERROR）** | **通过（`strict`，零队列满最高实测档）** |
| 180 | 5.556 | 27.778 | 2 / 4 | 7/7、13/13 | 2 轮 0 次；4 轮出现 3 次 `result=2` 限流告警 | 临界（`runtime` 通过，`strict` 不通过） |
| 185 | 5.405 | 27.027 | 2 | 7/7 | 2 轮出现 2 次 `result=2` 限流告警 | 临界（`runtime` 通过，`strict` 不通过） |
| 190 | 5.263 | 26.316 | 2（中止） | 1/7 | `salute` 136 ms 报 `result=2`，1.03 s TCP 反馈 `1.921 m/s > 1.900 m/s` 触发保护锁存 | 不通过 |

- **175 Hz 最高无队列满档明细（`cycles:=4`，总耗时 `21.53 s`）**：初始回零 + 4 轮 `salute → handshake → zero` 共 **13/13 段全部 `Goal reached, success!`**；各段到位时间相对规划时长延迟为 `salute` `2.068~2.070 s → 2.101~2.103 s`（`+31~+33 ms`，planned TCP upper bound `1.800 m/s`）、`handshake` `1.314 s → 1.351~1.352 s`（`+37~+38 ms`）、`zero` `1.233 s → 1.251 s`（`+18 ms`）；驱动全程零 WARN/ERROR，退出时正常打印 `Servo mode disabled.`。
- **100 / 150 / 170 Hz 留余量档**：均在 `cycles:=2`（7/7 段）下零 WARN/ERROR 通过；其中 `100 Hz` 延迟为 `salute +32/+33 ms`、`handshake +37/+37 ms`、`zero +18/+19 ms`，`150 Hz` 与 `170 Hz` 跟踪延迟与 `175 Hz` 基本一致且周期更细腻。

> 补充说明：当前 ARCS `5.0.0-alpha.31` 下，`servo_mode=1` 连续轨迹受 ARAL 10 ms 缓存步进约束，验收频率为 **100 Hz**；`servo_mode=5` 实测零队列满最优上限为 **175 Hz**（工程留余量建议 **150～170 Hz**）。换臂、换 ARCS 或改伺服模式/负载后均需重测。

启动与限速配置见 [A3 七轴单臂](a3.md)。通用参数见 [控制频率、伺服与恢复](control.md)。
