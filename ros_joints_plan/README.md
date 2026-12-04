# ros_joints_plan

`joints_plan` 使用 MoveIt 的 `manipulator` 规划组，在源码定义的两个六轴关节目标间交替规划并执行。速度比例为 0.5，每个目标执行后等待 1 秒，循环持续到 `Ctrl+C`。目标关节值见[演示源文件](src/joints_planning.cpp)。

## 使用 mock 硬件运行

两个终端分别加载同一工作区的 `install/setup.bash`，再分别运行。

```bash
# 终端 1
ros2 launch aubo_ros2_driver aubo_control.launch.py \
  aubo_type:=aubo_i5 use_fake_hardware:=true

# 终端 2
ros2 launch ros_joints_plan joints_plan.launch.py aubo_type:=aubo_i5
```

演示 launch 自带 `move_group` 和 `robot_state_publisher`。在同一 ROS 域运行时，直接使用这里的 MoveIt 入口即可。接入实机控制器时，先按实际工作空间核查这两个硬编码目标的可达性、碰撞间隙和路径。
