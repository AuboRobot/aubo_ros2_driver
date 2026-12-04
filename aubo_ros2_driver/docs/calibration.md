# URDF 校准

建议先根据机器人当前控制器返回的校准补偿生成校准版 URDF，再进行实机驱动、MoveIt 规划和轨迹验证。

如果直接使用未校准的默认 URDF，可能存在以下风险：

- 规划模型与真实机器人运动学参数不一致，末端位姿存在偏差。
- RViz、MoveIt 中显示的姿态和实机反馈不完全一致，影响问题定位。
- TCP 验证、轨迹复现、离线点位比对等依赖模型精度的功能，结果可能不可靠。

在工作区安装并检查 Python 依赖。以下示例使用虚拟环境。

```bash
cd ~/ws_jazzy
python3 -m venv .venv-calibration
source .venv-calibration/bin/activate
python3 -m pip install numpy 'pyaubo_sdk==0.27.1rc4'
python3 -c 'import numpy, pyaubo_sdk; print("校准依赖导入成功")'
```

Python 校准工具需要可导入的 Python SDK（例如 ARM64 / Python 3.12 的匹配 wheel）。C++ SDK 不包含 Python 模块。安装方式见 [AUBO 官方说明](https://developer.aubo-robotics.cn/guide_sdk/4_dev_preparation/2_installation.html)。

推荐方法：

```bash
cd ~/ws_jazzy
source /opt/ros/jazzy/setup.bash
python3 src/aubo_ros2_driver/aubo_description/scripts/calibrate_urdf_dh.py \
  --robot-model aubo_i5 \
  --robot-ip 192.168.3.100
deactivate
colcon build --packages-select aubo_description
source install/setup.bash
```

说明：

- 生成结果默认写入 `src/aubo_ros2_driver/aubo_description/urdf/<robot_model>_calibrated.urdf`。
- `--robot-ip` 需要显式传入。
- 运行前请确认当前 Python 环境可以导入 `numpy` 和 `pyaubo_sdk`。
- 生成后需要单独重新编译 `aubo_description` 包。
- 校准文件与具体机械臂对应，不能直接用于其他同型号机械臂。
- 驱动和 MoveIt 都要指定 `use_calibrated:=true`，`aubo_type` 保持原始型号，无需手动添加 `_calibrated`。该参数默认 `false`；启用后缺少校准 URDF 会直接报错。MoveIt 使用 KDL 根据加载的 URDF 求解运动学。
- 再次校准时给校准脚本传入 `--force` 可覆盖已有输出，然后执行 `colcon build --packages-select aubo_description`。重启驱动和 MoveIt，并在各终端重新 `source install/setup.bash`。启动时会按源 URDF 的更新时间刷新对应的 `.urdf.xacro`。

一台 ES3 的校准模型启动步骤见 [ES 控制柜与频率验收](es_cabinet.md)。
