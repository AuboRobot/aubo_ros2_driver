# Gazebo Classic 仿真

`aubo_gazebo` 提供 Gazebo Classic 入口，依赖 `gazebo_ros` 和 `gazebo_ros2_control`。仓库的 Ubuntu 24.04 / Jazzy [默认编译流程](../README.md#安装与编译ubuntu-2404--ros-2-jazzy)跳过该包，驱动回归使用 ros2_control mock 硬件。

在已安装 Gazebo Classic 依赖并构建该包的工作区中，可启动模型生成、关节状态广播和 RViz。

```bash
source install/setup.bash
ros2 launch aubo_gazebo aubo_gazebo.launch.py robot_type:=aubo_i5 launch_rviz:=true
```

该入口的型号参数为 `robot_type`，当前可选 `aubo_i5`、`aubo_C3`。要测试 Jazzy 的驱动和 MoveIt 链路，可以用 `aubo_control.launch.py use_fake_hardware:=true` 配合 [MoveIt 启动说明](../aubo_moveit_config/README.md)。
