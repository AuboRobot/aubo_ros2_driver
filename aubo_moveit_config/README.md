# MoveIt 与 RViz

## 本机规划与可视化

先在驱动终端启动匹配型号的 `aubo_control.launch.py`，由驱动提供关节状态、TF 和轨迹控制器。在另一终端加载同一工作区环境，启动 MoveIt 和 RViz。

```bash
source install/setup.bash
ros2 launch aubo_moveit_config aubo_moveit.launch.py aubo_type:=aubo_i5
```

`launch_rviz:=false` 仅启动 `move_group`。启用校准模型时，驱动与 MoveIt 使用相同的 `aubo_type`，并各自传入 `use_calibrated:=true`。七轴模型与侧装视角见 [A3 七轴单臂](../aubo_ros2_driver/docs/a3.md)。

只查看模型时，可以使用模型包的独立 RViz 查看器。

```bash
ros2 launch aubo_description aubo_viewer.launch.py robot_model:=aubo_i5
```

## 远程 RViz

在控制端启动驱动和 `move_group`，两条 launch 都保持 `launch_rviz:=false`。控制端与可视化主机需使用相同的 ROS 域，并且能互相发现 ROS 节点。在可视化主机上加载工作区，选择与控制端一致的模型。

```bash
ros2 launch aubo_moveit_config remote_moveit_rviz.launch.py aubo_type:=aubo_i5
```

远程 launch 只启动 RViz 和型号所需的显示坐标系。从控制端接收关节状态、TF 和规划场景，规划和执行请求仍由控制端处理。控制端使用模拟时钟时，可视化端也传入 `use_sim_time:=true`。

## SSH 和本机显示

`aubo_moveit.launch.py` 启动 RViz 时优先使用会话的 `DISPLAY`，包括 SSH X11 转发。无 `DISPLAY` 时，如果本机存在 X11 桌面 `:0`，它会尝试该桌面，并从当前用户的 GDM 或 `~/.Xauthority` 加载认证。可以用 `rviz_display:=:0` 显式选择服务器桌面。远程 RViz 入口使用可视化主机自己的 X11 会话。
