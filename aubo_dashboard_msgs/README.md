# aubo_dashboard_msgs

该包生成 Dashboard 的 ROS 接口定义。消息、服务与 action 分别位于 [msg/](msg/)、[srv/](srv/) 和 [action/](action/)。

实际可调用的机器人生命周期服务由驱动包的 `dashboard_client` 提供。启动方式和当前服务示例见 [Dashboard Client](../aubo_ros2_driver/docs/nodes.md#dashboard_client)。
