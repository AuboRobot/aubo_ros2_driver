# aubo_ros2_driver

遨博机器人ROS2驱动

## 安装与编译（Ubuntu 24.04 / ROS 2 Jazzy）

先建立 ROS 工作区，再把本仓库克隆到 `src` 下。克隆完成后目录为 `~/ws_jazzy/src/aubo_ros2_driver`，各个 ROS 包在该目录内。编译、校准和启动命令都在工作区根目录 `~/ws_jazzy` 执行。模型由 Git 子模块提供，首次克隆后必须初始化：

```bash
mkdir -p ~/ws_jazzy/src
cd ~/ws_jazzy/src
git clone --branch jazzy https://github.com/AuboRobot/aubo_ros2_driver.git
cd ~/ws_jazzy
git -C src/aubo_ros2_driver submodule update --init --recursive
python3 src/aubo_ros2_driver/scripts/prepare_description.py
source /opt/ros/jazzy/setup.bash
# 首次使用 rosdep 时按需执行 sudo rosdep init；已有配置无需重复初始化
rosdep update
rosdep install --from-paths src/aubo_ros2_driver --ignore-src -r -y --rosdistro jazzy \
  --skip-keys="gazebo_ros gazebo_ros2_control docker.io"
CMAKE_BUILD_PARALLEL_LEVEL=4 colcon build --base-paths src/aubo_ros2_driver --packages-skip aubo_gazebo \
  --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

`aubo_gazebo` 依赖 Gazebo Classic；上述 Jazzy 编译流程跳过此包及其两项依赖。驱动的仿真验收使用 ros2_control mock hardware。
`--base-paths src/aubo_ros2_driver` 只构建这次克隆进来的仓库。之后若在 `src` 下再放入其他仓库，它们不会被这次命令编进去。
内存较少时可将 `CMAKE_BUILD_PARALLEL_LEVEL` 降为 `2`。Docker 仅为测试依赖，本次未安装；需要 Docker 测试时移除对应 skip key。
请以普通用户运行 rosdep，按提示使用 sudo 安装系统包；不要直接用 root 运行 rosdep，否则可能找不到用户的 rosdep 缓存。

### 模型和 SDK

- 六轴模型通过子模块提供。公开模型版本包含六个未被引用的悬空 mesh 链接，`prepare_description.py` 会清理这些链接。运行后 Git 会显示子模块内的本地删除。
- CMake 按架构下载 C++ SDK `0.27.1-rc.4`，支持 Linux aarch64 与 x86_64。离线构建可将 `AUBO_SDK_ROOT` 指向预先解压的 SDK 根目录。
- `use_fake_hardware:=true` 通过 `mock_components/GenericSystem` 运行控制器和轨迹 action。

## 快速启动（aubo_i5）

```bash
# 两个终端分别加载工作区环境，再各运行一条 launch 命令
source install/setup.bash
ros2 launch aubo_ros2_driver aubo_control.launch.py aubo_type:=aubo_i5 robot_ip:=192.168.3.100 \
  use_fake_hardware:=false
ros2 launch aubo_moveit_config aubo_moveit.launch.py aubo_type:=aubo_i5
```

在 ROS 2 Jazzy 下，`aubo_moveit.launch.py` 可直接用于 RViz + MoveIt 联调。`launch_rviz` 默认为 `true`。

## 文档

- [AUBO A3 七轴单臂](aubo_ros2_driver/docs/a3.md)
- [驱动文档目录](aubo_ros2_driver/docs/README.md)
- [机器人模型](aubo_description/README.md)
- [控制器插件](aubo_controllers/README.md)
- [MoveIt 与 RViz](aubo_moveit_config/README.md)
- [关节轨迹演示](ros_joints_plan/README.md)
- [Gazebo Classic 仿真](aubo_gazebo/README.md)
- [ROS 消息与服务](aubo_msgs/README.md)
- [Dashboard 接口定义](aubo_dashboard_msgs/README.md)
- [变更记录](doc/CHANGELOG.md)
- [AUBO SDK 接口参考](https://docs.aubo-robotics.cn/arcs_api/index.html)
