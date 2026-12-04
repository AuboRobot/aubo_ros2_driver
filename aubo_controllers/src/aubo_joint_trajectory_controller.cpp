#include "aubo_controllers/aubo_joint_trajectory_controller.h"
#include "aubo_controllers/a3_tcp_speed_limit.h"
#include <lifecycle_msgs/msg/state.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp_action/create_server.hpp>
#include <urdf/model.h>
#include <algorithm>

namespace aubo_driver {
controller_interface::CallbackReturn AuboJointTrajectoryController::on_configure(
    const rclcpp_lifecycle::State &state)
{
    const auto result = JointTrajectoryController::on_configure(state);
    tcp_kinematics_.reset();
    if (result != controller_interface::CallbackReturn::SUCCESS) return result;

    auto node = get_node();
    try {
        const bool requested = auto_declare<bool>("a3_tcp_guard", false);
        urdf::Model model;
        const bool parsed = !get_robot_description().empty() && model.initString(get_robot_description());
        if (!requested && (!parsed || !a3_tcp::is_a3_model(model.getName()))) return result;
        if (!auto_declare<bool>("tcp_speed_limit_enabled", true)) {
            RCLCPP_WARN(node->get_logger(), "A3 TCP trajectory guard disabled by tcp_speed_limit_enabled.");
            return result;
        }
        if (!parsed || params_.allow_partial_joints_goal ||
            node->get_parameter("interpolation_method").as_string() != "splines") {
            throw std::invalid_argument("requires an A3 URDF, full joint goals and spline interpolation");
        }
        tcp_kinematics_.emplace(model, params_.joints,
            auto_declare<double>("tcp_tool_offset_max_m", a3_tcp::max_tool_offset_m));
    } catch (const std::exception &error) {
        RCLCPP_ERROR(node->get_logger(), "A3 TCP trajectory guard configuration failed: %s", error.what());
        return controller_interface::CallbackReturn::ERROR;
    }

    // Both JTC inputs share the same admission check. Keep JTC's normal goal,
    // cancellation, and preemption handling after validation.
    joint_command_subscriber_.reset();
    joint_command_subscriber_ = node->create_subscription<trajectory_msgs::msg::JointTrajectory>(
        "~/joint_trajectory", rclcpp::SystemDefaultsQoS(),
        [this](const trajectory_msgs::msg::JointTrajectory::SharedPtr message) {
            if (checkTcpTrajectory(*message)) topic_callback(message);
        });
    action_server_.reset();
    action_server_ = rclcpp_action::create_server<FollowJTrajAction>(
        node, std::string(node->get_name()) + "/follow_joint_trajectory",
        [this](const rclcpp_action::GoalUUID &uuid, std::shared_ptr<const FollowJTrajAction::Goal> goal) {
            return checkTcpTrajectory(goal->trajectory)
                ? goal_received_callback(uuid, goal) : rclcpp_action::GoalResponse::REJECT;
        },
        [this](const std::shared_ptr<rclcpp_action::ServerGoalHandle<FollowJTrajAction>> goal) {
            return goal_cancelled_callback(goal);
        },
        [this](const std::shared_ptr<rclcpp_action::ServerGoalHandle<FollowJTrajAction>> goal) {
            goal_accepted_callback(goal);
        });
    RCLCPP_INFO(node->get_logger(),
        "A3 TCP trajectory guard enabled: %.2f m/s command upper bound.",
        a3_tcp::command_speed_mps);
    return result;
}

bool AuboJointTrajectoryController::checkTcpTrajectory(
    const trajectory_msgs::msg::JointTrajectory &trajectory) const
{
    constexpr auto count = a3_tcp::joint_count;
    const auto &names = trajectory.joint_names;
    if (names.size() != count || trajectory.points.empty() ||
        !std::is_permutation(names.begin(), names.end(), params_.joints.begin())) return false;
    std::array<std::size_t, count> input_order{};
    for (std::size_t i = 0; i < count; ++i)
        input_order[i] = static_cast<std::size_t>(
            std::find(names.begin(), names.end(), params_.joints[i]) - names.begin());

    const auto finite = [](const std::vector<double> &values) {
        return std::all_of(values.begin(), values.end(), [](double value) { return std::isfinite(value); });
    };
    for (std::size_t i = 0; i < trajectory.points.size(); ++i) {
        const auto &end = trajectory.points[i];
        if (end.positions.size() != count || !finite(end.positions) ||
            (!end.velocities.empty() && (end.velocities.size() != count || !finite(end.velocities))) ||
            (!end.accelerations.empty() && (end.accelerations.size() != count || !finite(end.accelerations))) ||
            end.time_from_start.sec < 0 || end.time_from_start.nanosec >= 1000000000U) return false;
        // The start state at the execution timestamp can differ from the state
        // at admission. The hardware verifies every step of that splice.
        if (i == 0) continue;
        const auto &start = trajectory.points[i - 1];
        const double duration = (rclcpp::Duration(end.time_from_start) -
                                 rclcpp::Duration(start.time_from_start)).seconds();
        if (duration <= 0.0) return false;
        const bool velocities = !start.velocities.empty() && !end.velocities.empty();
        const bool accelerations = !start.accelerations.empty() && !end.accelerations.empty();
        a3_tcp::Curve curve{velocities ? (accelerations ? 5U : 3U) : 1U};
        for (std::size_t joint = 0; joint < count; ++joint) {
            const auto j = input_order[joint];
            curve.set_joint(joint, start.positions[j], end.positions[j], duration,
                velocities ? start.velocities[j] : 0.0, velocities ? end.velocities[j] : 0.0,
                accelerations ? start.accelerations[j] : 0.0, accelerations ? end.accelerations[j] : 0.0);
        }
        const double bound = tcp_kinematics_->speed_bound(curve, duration);
        if (!std::isfinite(bound) || bound > a3_tcp::command_speed_mps) {
            RCLCPP_WARN(get_node()->get_logger(),
                "Rejected A3 trajectory at segment %zu: TCP speed bound %.3f m/s exceeds %.3f m/s.",
                i, bound, a3_tcp::command_speed_mps);
            return false;
        }
    }
    return true;
}

controller_interface::InterfaceConfiguration
AuboJointTrajectoryController::state_interface_configuration() const
{
    auto config = JointTrajectoryController::state_interface_configuration();
    config.names.emplace_back("motion_status/execution_state");
    return config;
}

controller_interface::CallbackReturn AuboJointTrajectoryController::on_activate(
    const rclcpp_lifecycle::State &state)
{
    execution_state_interface_ = nullptr;
    for (const auto &interface : state_interfaces_) {
        if (interface.get_name() == "motion_status/execution_state") {
            execution_state_interface_ = &interface;
            break;
        }
    }
    if (!execution_state_interface_) {
        RCLCPP_ERROR(get_node()->get_logger(), "Missing motion_status/execution_state interface");
        return controller_interface::CallbackReturn::ERROR;
    }
    return JointTrajectoryController::on_activate(state);
}

controller_interface::return_type AuboJointTrajectoryController::update(
    const rclcpp::Time &time, const rclcpp::Duration &period)
{
    if (get_lifecycle_id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
        return controller_interface::return_type::OK;
    if (execution_state_interface_ && execution_state_interface_->get_value() == 0.0)
        return JointTrajectoryController::update(time, period);

    // Report the hardware fault before accepting a goal as successful.
    const auto active_goal = *rt_active_goal_.readFromRT();
    if (active_goal) {
        auto result = std::make_shared<FollowJTrajAction::Result>();
        result->error_code = FollowJTrajAction::Result::PATH_TOLERANCE_VIOLATED;
        result->error_string = execution_state_interface_ &&
            execution_state_interface_->get_value() == 1.0
            ? "AUBO motion paused by safety state or unavailable feedback; submit a new trajectory after recovery"
            : "AUBO hardware execution fault or invalid motion status";
        active_goal->setAborted(result);
        rt_active_goal_.writeFromNonRT(RealtimeGoalHandlePtr());
        rt_has_pending_goal_ = false;
        RCLCPP_WARN(get_node()->get_logger(), "%s", result->error_string.c_str());
    }

    read_state_from_state_interfaces(state_current_);
    // Do not overwrite a new action while its acceptance callback is still
    // installing it. It will be aborted by the next blocked update if needed.
    if (!rt_has_pending_goal_) {
        // Reuse the preallocated buffers while blocked; reset() reallocates.
        new_trajectory_msg_.initRT(set_hold_position());
    }
    for (std::size_t i = 0; i < dof_; ++i) {
        if (has_position_command_interface_)
            joint_command_interface_[0][i].get().set_value(state_current_.positions[i]);
        if (has_velocity_command_interface_)
            joint_command_interface_[1][i].get().set_value(0.0);
        if (has_acceleration_command_interface_)
            joint_command_interface_[2][i].get().set_value(0.0);
        if (has_effort_command_interface_)
            joint_command_interface_[3][i].get().set_value(0.0);
    }
    last_commanded_state_ = state_current_;
    std::fill(last_commanded_state_.velocities.begin(), last_commanded_state_.velocities.end(), 0.0);
    std::fill(last_commanded_state_.accelerations.begin(), last_commanded_state_.accelerations.end(), 0.0);
    return controller_interface::return_type::OK;
}
}  // namespace aubo_driver
PLUGINLIB_EXPORT_CLASS(aubo_driver::AuboJointTrajectoryController,
                       controller_interface::ControllerInterface)
