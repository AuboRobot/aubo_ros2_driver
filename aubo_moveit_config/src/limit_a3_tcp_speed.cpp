#include "aubo_controllers/a3_tcp_speed_limit.h"

#include <cstdint>
#include <limits>

#include <moveit/planning_interface/planning_response_adapter.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace aubo_moveit {

class LimitA3TcpSpeed : public planning_interface::PlanningResponseAdapter {
public:
    void initialize(const rclcpp::Node::SharedPtr& node, const std::string&) override
    {
        const char* name = "tcp_tool_offset_max_m";
        tool_radius_ = node->has_parameter(name) ? node->get_parameter(name).as_double()
            : node->declare_parameter(name, aubo_driver::a3_tcp::max_tool_offset_m);
        if (!(tool_radius_ >= 0.0 && tool_radius_ <= aubo_driver::a3_tcp::max_tool_offset_m))
            throw std::invalid_argument("tcp_tool_offset_max_m must be between 0 and 0.10");
        RCLCPP_INFO(node->get_logger(),
            "A3 TCP retiming enabled: %.2f m/s planning upper bound, max tool offset %.3f m.",
            aubo_driver::a3_tcp::planning_speed_mps, tool_radius_);
    }

    std::string getDescription() const override { return "Limit A3 TCP linear speed"; }

    void adapt(const planning_scene::PlanningSceneConstPtr&,
               const planning_interface::MotionPlanRequest&,
               planning_interface::MotionPlanResponse& response) const override
    {
        if (!response.error_code) return;
        const auto logger = rclcpp::get_logger("aubo_moveit.limit_a3_tcp_speed");
        try {
            if (!response.trajectory || !response.trajectory->getGroup() ||
                response.trajectory->getWayPointCount() == 0) {
                throw std::invalid_argument("empty trajectory or missing joint group");
            }
            auto& trajectory = *response.trajectory;
            const auto* group = trajectory.getGroup();
            const auto& indices = group->getVariableIndexList();
            const aubo_driver::a3_tcp::Kinematics kinematics(
                *trajectory.getRobotModel()->getURDF(), group->getVariableNames(), tool_radius_);

            double peak = 0.0;
            for (std::size_t i = 0; i < trajectory.getWayPointCount(); ++i) {
                const auto& end = trajectory.getWayPoint(i);
                if (!end.hasVelocities() || !end.hasAccelerations()) {
                    throw std::invalid_argument("expected positions, velocities and accelerations from TOTG");
                }
                for (int joint : indices) {
                    if (!std::isfinite(end.getVariablePositions()[joint]) ||
                        !std::isfinite(end.getVariableVelocities()[joint]) ||
                        !std::isfinite(end.getVariableAccelerations()[joint])) {
                        throw std::invalid_argument("non-finite trajectory state");
                    }
                }
                const double duration = trajectory.getWayPointDurationFromPrevious(i);
                if (!std::isfinite(duration) || duration < 0.0 || (i > 0 && duration == 0.0)) {
                    throw std::invalid_argument("invalid trajectory segment duration");
                }
                if (i == 0) continue;
                const auto& start = trajectory.getWayPoint(i - 1);
                aubo_driver::a3_tcp::Curve curve{5};
                for (std::size_t j = 0; j < indices.size(); ++j) {
                    const int joint = indices[j];
                    curve.set_joint(j, start.getVariablePositions()[joint],
                        end.getVariablePositions()[joint], duration, start.getVariableVelocities()[joint],
                        end.getVariableVelocities()[joint], start.getVariableAccelerations()[joint],
                        end.getVariableAccelerations()[joint]);
                }
                peak = std::max(peak, kinematics.speed_bound(curve, duration));
            }
            if (!std::isfinite(peak)) throw std::invalid_argument("non-finite TCP speed bound");
            const double stretch = peak / aubo_driver::a3_tcp::planning_speed_mps;
            if (stretch <= 1.0) return;

            double elapsed = 0.0;
            for (std::size_t i = 0; i < trajectory.getWayPointCount(); ++i) {
                const double duration = trajectory.getWayPointDurationFromPrevious(i) * stretch;
                elapsed += duration;
                if (!std::isfinite(elapsed) || elapsed >= std::numeric_limits<int32_t>::max()) {
                    throw std::invalid_argument("retimed duration is out of range");
                }
                trajectory.setWayPointDurationFromPrevious(i, duration);
                auto& waypoint = *trajectory.getWayPointPtr(i);
                for (int joint : indices) {
                    waypoint.setVariableVelocity(joint, waypoint.getVariableVelocities()[joint] / stretch);
                    waypoint.setVariableAcceleration(joint,
                        waypoint.getVariableAccelerations()[joint] / stretch / stretch);
                }
            }
            RCLCPP_INFO(logger, "A3 TCP speed bound %.3f m/s. Stretched trajectory time by %.3f.",
                peak, stretch);
        } catch (const std::exception& error) {
            RCLCPP_ERROR(logger, "A3 TCP speed check rejected trajectory: %s", error.what());
            response.trajectory.reset();
            response.error_code = moveit::core::MoveItErrorCode::INVALID_MOTION_PLAN;
        }
    }

private:
    double tool_radius_{aubo_driver::a3_tcp::max_tool_offset_m};
};

}  // namespace aubo_moveit

PLUGINLIB_EXPORT_CLASS(aubo_moveit::LimitA3TcpSpeed, planning_interface::PlanningResponseAdapter)
