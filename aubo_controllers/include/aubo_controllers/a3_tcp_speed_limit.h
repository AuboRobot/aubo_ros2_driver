#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <urdf_model/model.h>

namespace aubo_driver::a3_tcp {

// The cabinet enforces the final limit. Keep headroom for command timing
// variation, feedback latency and physical tracking error.
inline constexpr double cabinet_speed_mps = 2.0;
inline constexpr double planning_speed_mps = cabinet_speed_mps - 0.20;
inline constexpr double command_speed_mps = cabinet_speed_mps - 0.10;
inline constexpr double feedback_speed_mps = cabinet_speed_mps - 0.10;
inline constexpr double max_tool_offset_m = 0.1;

inline bool is_a3_model(const std::string& name)
{
    return name == "aubo_A3" || name == "aubo_A3_L" || name == "aubo_A3_R";
}

inline bool valid_tool_offset(const std::vector<double>& offset,
    double tool_radius = max_tool_offset_m)
{
    return offset.size() == 6 &&
        std::all_of(offset.begin(), offset.end(), [](double value) { return std::isfinite(value); }) &&
        std::hypot(offset[0], offset[1], offset[2]) <= tool_radius;
}

inline constexpr std::size_t joint_count = 7;
using Joints = std::array<double, joint_count>;

struct Curve {
    std::size_t degree;
    std::array<Joints, 6> points{};

    void set_joint(std::size_t j, double p0, double p1, double duration,
        double v0 = 0.0, double v1 = 0.0, double a0 = 0.0, double a1 = 0.0)
    {
        points[0][j] = p0;
        points[degree][j] = p1;
        if (degree == 1) return;
        points[1][j] = p0 + v0 * duration / degree;
        points[degree - 1][j] = p1 - v1 * duration / degree;
        if (degree == 3) return;
        points[2][j] = 2.0 * points[1][j] - p0 + a0 * duration * duration / 20.0;
        points[3][j] = 2.0 * points[4][j] - p1 + a1 * duration * duration / 20.0;
    }

    void split(Curve& left, Curve& right) const
    {
        auto levels = points;
        left.points[0] = levels[0];
        right.points[degree] = levels[degree];
        for (std::size_t level = 1; level <= degree; ++level) {
            for (std::size_t i = 0; i <= degree - level; ++i)
                for (std::size_t j = 0; j < joint_count; ++j)
                    levels[i][j] = 0.5 * levels[i][j] + 0.5 * levels[i + 1][j];
            left.points[level] = levels[0];
            right.points[degree - level] = levels[degree - level];
        }
    }
};

class Kinematics {
public:
    Kinematics(const urdf::ModelInterface& model, const std::vector<std::string>& joint_names,
               double tool_radius = max_tool_offset_m)
        : tool_radius_(tool_radius)
    {
        if (!(tool_radius_ >= 0.0 && tool_radius_ <= max_tool_offset_m)) {
            throw std::invalid_argument("tcp_tool_offset_max_m must be between 0 and 0.10");
        }
        Joints radii{};
        auto link = model.getLink("flange");
        double length = tool_radius_;
        while (link && link->parent_joint) {
            const auto& joint = *link->parent_joint;
            Link step{joint.parent_to_joint_origin_transform, joint.axis, joint_count};
            if (joint.type != urdf::Joint::FIXED) {
                const auto it = std::find(joint_names.begin(), joint_names.end(), joint.name);
                if (joint.type != urdf::Joint::REVOLUTE || joint.mimic || it == joint_names.end() ||
                    joint_names.size() != joint_count || !(std::abs(norm(step.axis) - 1.0) <= 1e-9)) {
                    throw std::invalid_argument("unsupported joint in the A3 flange chain: " + joint.name);
                }
                step.index = static_cast<std::size_t>(it - joint_names.begin());
                radii[step.index] = length;
            }
            chain_.push_back(step);
            length += norm(step.origin.position);
            link = model.getLink(joint.parent_link_name);
        }
        if (!std::all_of(radii.begin(), radii.end(),
                [](double radius) { return std::isfinite(radius) && radius > 0.0; })) {
            throw std::invalid_argument("A3 TCP guard requires all seven joints in the flange chain");
        }
        std::reverse(chain_.begin(), chain_.end());
        std::size_t i = 0;
        for (const auto& link_step : chain_) {
            if (link_step.index == joint_count) continue;
            order_[i] = link_step.index;
            radii_[i++] = radii[link_step.index];
        }
    }

    double speed_bound(const Curve& curve, double duration, unsigned subdivisions = 6) const
    {
        if (!(duration > 0.0) || !std::isfinite(duration))
            return std::numeric_limits<double>::infinity();
        for (std::size_t i = 0; i <= curve.degree; ++i)
            for (double position : curve.points[i])
                if (!std::isfinite(position)) return std::numeric_limits<double>::infinity();
        return bound_segment(curve, duration, subdivisions);
    }

private:
    struct Link {
        urdf::Pose origin;
        urdf::Vector3 axis;
        std::size_t index;
    };

    static double norm(const urdf::Vector3& vector)
    {
        return std::hypot(vector.x, vector.y, vector.z);
    }

    double bound_segment(const Curve& curve, double duration, unsigned depth) const
    {
        Curve left{curve.degree}, right{curve.degree};
        curve.split(left, right);
        const auto& midpoint = left.points[curve.degree];

        std::array<urdf::Vector3, joint_count> axes, origins;
        urdf::Rotation rotation;
        urdf::Vector3 flange;
        for (const auto& link : chain_) {
            flange = flange + rotation * link.origin.position;
            rotation = rotation * link.origin.rotation;
            if (link.index == joint_count) continue;
            const auto i = link.index;
            origins[i] = flange;
            axes[i] = rotation * link.axis;
            const double half = 0.5 * midpoint[i];
            const double sine = std::sin(half);
            rotation = rotation * urdf::Rotation(
                link.axis.x * sine, link.axis.y * sine, link.axis.z * sine, std::cos(half));
        }
        std::array<urdf::Vector3, joint_count> columns;
        Joints variation{};
        for (std::size_t j = 0; j < joint_count; ++j) {
            const auto& a = axes[j];
            const double x = flange.x - origins[j].x;
            const double y = flange.y - origins[j].y;
            const double z = flange.z - origins[j].z;
            columns[j] = {a.y * z - a.z * y, a.z * x - a.x * z, a.x * y - a.y * x};
            for (std::size_t i = 0; i <= curve.degree; ++i)
                variation[j] = std::max(variation[j], std::abs(curve.points[i][j] - midpoint[j]));
        }

        // For column j, upstream rotations can rotate both its axis and lever
        // arm. Downstream rotations can shift the TCP by their radius times
        // their angular change. The position control hull bounds those changes.
        double proximal = 0.0, distal = 0.0;
        for (std::size_t i = 0; i < joint_count; ++i)
            distal += radii_[i] * variation[order_[i]];
        Joints column_error{};
        for (std::size_t i = 0; i < joint_count; ++i) {
            const auto j = order_[i];
            column_error[j] = 2.0 * radii_[i] * proximal + std::max(0.0, distal);
            proximal += variation[j];
            distal -= radii_[i] * variation[j];
        }

        // At the midpoint Jacobian, the velocity curve lies in the convex
        // hull of its derivative control vectors. Add the worst Jacobian
        // change for each vector, including any allowed flange-to-TCP offset.
        double upper = 0.0, endpoint_reference = 0.0;
        for (std::size_t i = 0; i < curve.degree; ++i) {
            urdf::Vector3 linear, angular;
            double error = 0.0;
            for (std::size_t j = 0; j < joint_count; ++j) {
                const double v = curve.degree * (curve.points[i + 1][j] - curve.points[i][j]) / duration;
                linear.x += v * columns[j].x;
                linear.y += v * columns[j].y;
                linear.z += v * columns[j].z;
                angular.x += v * axes[j].x;
                angular.y += v * axes[j].y;
                angular.z += v * axes[j].z;
                error += std::abs(v) * column_error[j];
            }
            const double nominal = norm(linear) + tool_radius_ * norm(angular);
            if (!std::isfinite(nominal + error)) return std::numeric_limits<double>::infinity();
            upper = std::max(upper, nominal + error);
            if (i == 0 || i + 1 == curve.degree)
                endpoint_reference = std::max(endpoint_reference, nominal - error);
        }
        if (depth == 0 || upper - endpoint_reference <= 0.03) return upper;
        return std::min(upper, std::max(bound_segment(left, duration * 0.5, depth - 1),
                                        bound_segment(right, duration * 0.5, depth - 1)));
    }

    std::vector<Link> chain_;
    std::array<std::size_t, joint_count> order_{};
    Joints radii_{};
    double tool_radius_;
};

}  // namespace aubo_driver::a3_tcp
