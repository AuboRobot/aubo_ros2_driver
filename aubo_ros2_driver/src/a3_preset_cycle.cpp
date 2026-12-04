#include "aubo_controllers/a3_tcp_speed_limit.h"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <srdfdom/model.h>
#include <std_msgs/msg/string.hpp>
#include <urdf/model.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <future>
#include <map>
#include <optional>

namespace {
using namespace std::chrono_literals;
namespace tcp = aubo_driver::a3_tcp;
using Follow = control_msgs::action::FollowJointTrajectory;
using Clock = std::chrono::steady_clock;
volatile std::sig_atomic_t stop_requested = 0;

void stop(int)
{
    stop_requested = 1;
}

class PresetCycle {
public:
    PresetCycle()
        : node_(std::make_shared<rclcpp::Node>("a3_preset_cycle")),
          controller_(node_->declare_parameter<std::string>("controller", "joint_trajectory_controller")),
          cycles_(node_->declare_parameter<int>("cycles", 1))
    {
        if (controller_.empty() || cycles_ < 0) {
            throw std::invalid_argument("controller must be named and cycles must be >= 0");
        }
        for (std::size_t i = 1; i <= tcp::joint_count; ++i)
            joints_.push_back("joint_link" + std::to_string(i));
        executor_.add_node(node_);
        client_ = rclcpp_action::create_client<Follow>(node_, controller_ + "/follow_joint_trajectory");
        parameters_ = std::make_shared<rclcpp::AsyncParametersClient>(node_, controller_);
        state_subscription_ = node_->create_subscription<sensor_msgs::msg::JointState>(
            "joint_states", rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::JointState::ConstSharedPtr message) {
                state_ = message;
                state_time_ = Clock::now();
            });
        description_subscription_ = node_->create_subscription<std_msgs::msg::String>(
            "robot_description", rclcpp::QoS(1).transient_local(),
            [this](const std_msgs::msg::String& message) { description_ = message.data; });
    }

    void run()
    {
        if (!wait_until([this] {
            return client_->action_server_is_ready() && parameters_->service_is_ready() && !description_.empty();
        }, 15s)) {
            if (stop_requested) return;
            throw std::runtime_error("timed out waiting for ros2_control action, parameters or robot_description");
        }
        urdf::Model model;
        if (!model.initString(description_) || model.getName() != "aubo_A3_L")
            throw std::runtime_error("this cycle requires the active aubo_A3_L robot description");

        auto settings = parameters_->get_parameters({"tcp_speed_limit_enabled", "tcp_tool_offset_max_m"});
        if (!wait_until([&] { return ready(settings); }, 3s)) {
            if (stop_requested) return;
            throw std::runtime_error("timed out reading the TCP speed guard configuration");
        }
        const auto result = settings.get();
        if (result.size() != 2 || result[0].get_type() != rclcpp::ParameterType::PARAMETER_BOOL ||
            !result[0].as_bool() || result[1].get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
            throw std::runtime_error("start the A3 controller with tcp_speed_limit_enabled:=true");
        }
        kinematics_.emplace(model, joints_, result[1].as_double());
        load_poses(model);

        RCLCPP_INFO(node_->get_logger(),
            "SRDF cycle: zero -> salute -> handshake -> zero; velocity scale 1.0, TCP cap %.2f m/s, tool offset <= %.3f m",
            tcp::planning_speed_mps, result[1].as_double());
        if (!move_to("zero")) return;
        for (int cycle = 0; !stop_requested && (cycles_ == 0 || cycle < cycles_); ++cycle) {
            for (const char* name : {"salute", "handshake", "zero"}) {
                if (!move_to(name)) return;
            }
            RCLCPP_INFO(node_->get_logger(), "Completed SRDF cycle %d", cycle + 1);
        }
    }

private:
    template<typename Future>
    static bool ready(Future& future)
    {
        return future.wait_for(0s) == std::future_status::ready;
    }

    template<typename Predicate, typename Duration>
    bool wait_until(Predicate predicate, Duration timeout, bool finish_on_stop = false)
    {
        const auto deadline = Clock::now() + timeout;
        while (rclcpp::ok() && Clock::now() < deadline && (finish_on_stop || !stop_requested)) {
            if (predicate()) return true;
            executor_.spin_once(20ms);
        }
        return predicate();
    }

    void load_poses(const urdf::Model& model)
    {
        const auto path = ament_index_cpp::get_package_share_directory("aubo_ros2_driver") +
            "/urdf/aubo_A3_L.srdf";
        srdf::Model srdf;
        if (!srdf.initFile(model, path)) throw std::runtime_error("could not read " + path);

        for (std::size_t i = 0; i < joints_.size(); ++i) {
            const auto joint = model.getJoint(joints_[i]);
            if (!joint || !joint->limits ||
                !std::isfinite(joint->limits->velocity) || joint->limits->velocity <= 0.0)
                throw std::runtime_error("missing URDF limits for " + joints_[i]);
            limits_[i] = *joint->limits;
        }
        for (const char* name : {"zero", "salute", "handshake"}) {
            const auto& states = srdf.getGroupStates();
            const auto it = std::find_if(states.begin(), states.end(), [name](const auto& state) {
                return state.group_ == "manipulator" && state.name_ == name;
            });
            if (it == states.end()) throw std::runtime_error(std::string("missing SRDF pose ") + name);
            auto& pose = poses_[name];
            for (std::size_t i = 0; i < joints_.size(); ++i) {
                const auto field = it->joint_values_.find(joints_[i]);
                if (field == it->joint_values_.end() || field->second.size() != 1 ||
                    !inside_limits(i, field->second.front()))
                    throw std::runtime_error(std::string("invalid SRDF pose ") + name + " / " + joints_[i]);
                pose[i] = field->second.front();
            }
        }
    }

    bool inside_limits(std::size_t i, double q) const
    {
        return std::isfinite(q) && q >= limits_[i].lower && q <= limits_[i].upper;
    }

    std::optional<tcp::Joints> stationary_joints(Clock::time_point since) const
    {
        if (!state_ || state_time_ < since ||
            state_->name.size() != state_->position.size() ||
            state_->name.size() != state_->velocity.size()) return {};
        tcp::Joints positions{};
        for (std::size_t i = 0; i < joints_.size(); ++i) {
            const auto it = std::find(state_->name.begin(), state_->name.end(), joints_[i]);
            if (it == state_->name.end()) return {};
            const auto index = static_cast<std::size_t>(it - state_->name.begin());
            const double velocity = state_->velocity[index];
            if (!inside_limits(i, state_->position[index]) || !std::isfinite(velocity) ||
                std::abs(velocity) >= 0.02) return {};
            positions[i] = state_->position[index];
        }
        return positions;
    }

    bool move_to(const char* name)
    {
        const auto since = Clock::now();
        std::optional<tcp::Joints> start;
        if (!wait_until([&] { start = stationary_joints(since); return start.has_value(); }, 5s)) {
            if (stop_requested) return false;
            throw std::runtime_error("no fresh stationary seven-axis joint state within limits");
        }
        if (stop_requested) return false;
        const auto& target = poses_.at(name);
        tcp::Curve curve{5};
        double duration = 0.25;
        // With zero velocity and acceleration at both ends, the quintic's
        // peaks are (15/8)*dq/T, (10/sqrt(3))*dq/T^2, and 60*dq/T^3.
        // ARCS 5.0.0-alpha.31 servo_mode=1 OTG uses a_max = 10.4719755 rad/s^2
        // and j_max = 8 * a_max = 83.7758 rad/s^3; leave 25% headroom so online
        // OTG replanning does not saturate or fail time synchronization.
        constexpr double arcs_a3_joint_acceleration = 10.4719755;
        constexpr double arcs_otg_headroom = 0.75;
        constexpr double a3_joint_acceleration = arcs_a3_joint_acceleration * arcs_otg_headroom;
        constexpr double a3_joint_jerk = (8.0 * arcs_a3_joint_acceleration) * arcs_otg_headroom;
        for (std::size_t i = 0; i < joints_.size(); ++i) {
            const double delta = std::abs(target[i] - (*start)[i]);
            duration = std::max({duration, (15.0 / 8.0) * delta / limits_[i].velocity,
                std::sqrt((10.0 / std::sqrt(3.0)) * delta / a3_joint_acceleration),
                std::cbrt(60.0 * delta / a3_joint_jerk)});
            curve.set_joint(i, (*start)[i], target[i], 1.0);
        }
        const double unit_tcp_bound = kinematics_->speed_bound(curve, 1.0);
        duration = std::max(duration, unit_tcp_bound / tcp::planning_speed_mps);
        if (!std::isfinite(duration)) throw std::runtime_error("invalid TCP speed bound");
        const auto duration_ms = std::chrono::milliseconds(
            static_cast<int64_t>(std::ceil(1000.0 * duration)));

        Follow::Goal goal;
        goal.trajectory.joint_names = joints_;
        trajectory_msgs::msg::JointTrajectoryPoint first;
        first.positions.assign(start->begin(), start->end());
        first.velocities.assign(joints_.size(), 0.0);
        first.accelerations.assign(joints_.size(), 0.0);
        auto last = first;
        last.positions.assign(target.begin(), target.end());
        last.time_from_start = rclcpp::Duration(duration_ms);
        goal.trajectory.points = {first, last};

        RCLCPP_INFO(node_->get_logger(), "Sending %s: %.3f s, planned TCP upper bound %.3f m/s",
            name, std::chrono::duration<double>(duration_ms).count(),
            unit_tcp_bound / std::chrono::duration<double>(duration_ms).count());
        auto accepted = client_->async_send_goal(goal);
        if (!wait_until([&] { return ready(accepted); }, 5s, true))
            throw std::runtime_error(std::string("controller did not acknowledge ") + name);

        auto handle = accepted.get();
        if (!handle) throw std::runtime_error(std::string("controller rejected ") + name);
        auto feedback = client_->async_get_result(handle);
        if (!wait_until([&] { return ready(feedback); }, duration_ms + 8s) || stop_requested) {
            if (!ready(feedback)) {
                auto cancel = client_->async_cancel_goal(handle);
                if (!wait_until([&] { return ready(cancel); }, 2s, true) ||
                    cancel.get()->goals_canceling.empty())
                    RCLCPP_WARN(node_->get_logger(), "Controller did not acknowledge cancellation of %s.", name);
                else
                    wait_until([&] { return ready(feedback); }, 2s, true);
            }
            if (stop_requested) return false;
            throw std::runtime_error(std::string("controller timed out on ") + name);
        }
        const auto result = feedback.get();
        if (result.code != rclcpp_action::ResultCode::SUCCEEDED || !result.result ||
            result.result->error_code != Follow::Result::SUCCESSFUL) {
            const std::string detail = result.result ? result.result->error_string : "no result";
            throw std::runtime_error(std::string("controller failed at ") + name + ": " + detail);
        }
        RCLCPP_INFO(node_->get_logger(), "Reached %s", name);
        return true;
    }

    rclcpp::Node::SharedPtr node_;
    std::string controller_;
    int cycles_;
    rclcpp::executors::SingleThreadedExecutor executor_;
    rclcpp_action::Client<Follow>::SharedPtr client_;
    rclcpp::AsyncParametersClient::SharedPtr parameters_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr state_subscription_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_subscription_;
    sensor_msgs::msg::JointState::ConstSharedPtr state_;
    Clock::time_point state_time_{};
    std::string description_;
    std::vector<std::string> joints_;
    std::array<urdf::JointLimits, tcp::joint_count> limits_;
    std::optional<tcp::Kinematics> kinematics_;
    std::map<std::string, tcp::Joints> poses_;
};
}  // namespace

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    int status = 0;
    try {
        PresetCycle cycle;
        cycle.run();
    } catch (const std::exception& error) {
        RCLCPP_ERROR(rclcpp::get_logger("a3_preset_cycle"), "%s", error.what());
        status = 1;
    }
    rclcpp::shutdown();
    return status;
}
