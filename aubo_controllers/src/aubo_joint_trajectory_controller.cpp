#include "aubo_controllers/aubo_joint_trajectory_controller.h"
#include <lifecycle_msgs/msg/state.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <algorithm>

namespace aubo_driver {
controller_interface::InterfaceConfiguration
AuboJointTrajectoryController::command_interface_configuration() const
{
    auto config = JointTrajectoryController::command_interface_configuration();
    config.names.emplace_back("motion_status/jtc_hold_ack");
    return config;
}

controller_interface::InterfaceConfiguration
AuboJointTrajectoryController::state_interface_configuration() const
{
    auto config = JointTrajectoryController::state_interface_configuration();
    config.names.emplace_back("motion_status/execution_state");
    config.names.emplace_back("robot_manage/get_handguide_enabled");
    return config;
}

controller_interface::CallbackReturn AuboJointTrajectoryController::on_activate(
    const rclcpp_lifecycle::State &state)
{
    drain_after_handguide_ = false;
    hold_ack_ = nullptr;
    for (auto &interface : command_interfaces_) {
        if (interface.get_name() == "motion_status/jtc_hold_ack") {
            hold_ack_ = &interface;
            hold_ack_->set_value(0.0);
            break;
        }
    }
    if (!hold_ack_) {
        RCLCPP_ERROR(get_node()->get_logger(), "Missing motion_status/jtc_hold_ack interface");
        return controller_interface::CallbackReturn::ERROR;
    }
    execution_state_interface_ = nullptr;
    handguide_ = nullptr;
    for (const auto &interface : state_interfaces_) {
        if (interface.get_name() == "motion_status/execution_state") {
            execution_state_interface_ = &interface;
        } else if (interface.get_name() == "robot_manage/get_handguide_enabled") {
            handguide_ = &interface;
        }
    }
    if (!execution_state_interface_ || !handguide_) {
        RCLCPP_ERROR(get_node()->get_logger(), "Missing execution state or handguide interface");
        return controller_interface::CallbackReturn::ERROR;
    }
    return JointTrajectoryController::on_activate(state);
}

controller_interface::return_type AuboJointTrajectoryController::update(
    const rclcpp::Time &time, const rclcpp::Duration &period)
{
    if (get_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
        return controller_interface::return_type::OK;
    hold_ack_->set_value(0.0);
    // Drain commands queued between the last paused update and recovery.
    const bool ready = execution_state_interface_ && execution_state_interface_->get_value() == 0.0;
    if (handguide_->get_value() == 1.0) drain_after_handguide_ = true;
    if (ready && !drain_after_handguide_)
        return JointTrajectoryController::update(time, period);

    // Do this before the base controller can declare the last point successful.
    // Humble ControllerManager::write() does not propagate hardware failures to
    // JTC's action. Hardware state survives on_error()/SDK cleanup for this check.
    const auto active_goal = *rt_active_goal_.readFromRT();
    if (active_goal) {
        auto result = std::make_shared<FollowJTrajAction::Result>();
        result->error_code = FollowJTrajAction::Result::PATH_TOLERANCE_VIOLATED;
        result->error_string = drain_after_handguide_
            ? "AUBO handguide interrupted motion; submit a new trajectory after recovery"
            : execution_state_interface_ &&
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
        auto hold = set_hold_position();
        auto &point = hold->points.front();
        std::fill(point.velocities.begin(), point.velocities.end(), 0.0);
        std::fill(point.accelerations.begin(), point.accelerations.end(), 0.0);
        traj_msg_external_point_ptr_.writeFromNonRT(hold);
        if (ready) drain_after_handguide_ = false;
        if (!active_goal && !ready && execution_state_interface_->get_value() == 1.0)
            hold_ack_->set_value(1.0);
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
