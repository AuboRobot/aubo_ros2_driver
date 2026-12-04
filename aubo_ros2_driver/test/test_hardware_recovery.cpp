#include "aubo_hardware_interface.h"
#include <fstream>
#include <gtest/gtest.h>
#include <iterator>

namespace aubo_driver {
class AuboHardwareInterfaceRecoveryTest : public ::testing::Test {
protected:
    AuboHardwareInterface hw;
    void ready() {
        hw.robot_mode_ = RobotModeType::Running;
        hw.safety_mode_ = SafetyModeType::Normal;
        hw.last_motion_feedback_ = std::chrono::steady_clock::now();
    }
    hardware_interface::return_type write() {
        return hw.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(.01));
    }
    void safetyPause() {
        ready();
        hw.position_controller_running_ = true;
        hw.servo_mode_start_ = true;
        hw.servo_mode_pending_ = true;
        hw.robot_mode_ = RobotModeType::PowerOff;
        EXPECT_EQ(write(), hardware_interface::return_type::OK);
        EXPECT_FALSE(hw.servo_fault_latched_);
        EXPECT_FALSE(hw.servo_mode_start_);
        EXPECT_FALSE(hw.servo_mode_pending_);
        EXPECT_TRUE(hw.motion_command_paused_);
        // Disable motion so recovery can be exercised without a robot RPC.
        hw.position_controller_running_ = false;
        ready();
        EXPECT_EQ(write(), hardware_interface::return_type::OK);
        EXPECT_FALSE(hw.servo_fault_latched_);
        EXPECT_FALSE(hw.motion_command_paused_);
    }
    void feedbackPauseAndRecover() {
        ready();
        hw.position_controller_running_ = true;
        hw.last_motion_feedback_ -= std::chrono::milliseconds(150);
        EXPECT_EQ(write(), hardware_interface::return_type::OK);
        EXPECT_TRUE(hw.motion_command_paused_);
        EXPECT_FALSE(hw.servo_fault_latched_);
        hw.position_controller_running_ = false;
        ready();
        EXPECT_EQ(write(), hardware_interface::return_type::OK);
        EXPECT_FALSE(hw.motion_command_paused_);
    }
    void sustainedFeedbackFailure() {
        ready();
        hw.position_controller_running_ = true;
        hw.last_motion_feedback_ -= std::chrono::seconds(2);
        EXPECT_EQ(write(), hardware_interface::return_type::ERROR);
        ready();
        EXPECT_EQ(write(), hardware_interface::return_type::ERROR);
        EXPECT_TRUE(hw.servo_fault_latched_);
    }
    void safetyResultWaitsForNewFeedback() {
        ready();
        hw.motion_execution_state_ = 0.0;
        hw.position_controller_running_ = true;
        hw.velocity_controller_running_ = true;  // Avoid any RPC in the recovery cycle.
        hw.actual_q_.assign(6, .25);
        for (int result : {207, 208, 209, 210, 211, 212}) {
            EXPECT_EQ(hw.processServoResult(result, 0), 0);
            EXPECT_FALSE(hw.servo_fault_latched_);
            EXPECT_EQ(hw.motion_execution_state_, 1.0);
            // Cached Normal/Running is insufficient after a rejection.
            EXPECT_EQ(write(), hardware_interface::return_type::OK);
            EXPECT_TRUE(hw.safety_return_pause_);
            EXPECT_TRUE(hw.motion_command_paused_);
            EXPECT_EQ(hw.motion_execution_state_, 1.0);
            // New feedback still unsafe must keep output paused.
            ready();
            hw.robot_mode_ = RobotModeType::PowerOff;
            EXPECT_EQ(write(), hardware_interface::return_type::OK);
            EXPECT_EQ(hw.motion_execution_state_, 1.0);
            // Fresh ready feedback releases the pause, with commands resynced.
            ready();
            EXPECT_EQ(write(), hardware_interface::return_type::OK);
            EXPECT_FALSE(hw.safety_return_pause_);
            EXPECT_FALSE(hw.motion_command_paused_);
            EXPECT_EQ(hw.motion_execution_state_, 0.0);
            for (double q : hw.aubo_position_commands_) EXPECT_DOUBLE_EQ(q, .25);
        }
    }
    void faultStatusSurvivesCleanup() {
        ready();
        hw.motion_execution_state_ = 0.0;
        EXPECT_EQ(hw.latchServoFault("test"), hardware_interface::return_type::ERROR);
        EXPECT_EQ(hw.motion_execution_state_, 2.0);
        hw.on_error(rclcpp_lifecycle::State());
        hw.refreshMotionStatus();
        EXPECT_EQ(hw.motion_execution_state_, 2.0);
        EXPECT_EQ(write(), hardware_interface::return_type::ERROR);
    }
    void stateIsPublishedBeforeUpdate() {
        ready();
        hw.motion_execution_state_ = 0.0;
        hw.safety_mode_ = SafetyModeType::ProtectiveStop;
        hw.read(rclcpp::Time(0), rclcpp::Duration::from_seconds(.01));
        EXPECT_EQ(hw.motion_execution_state_, 1.0);
        EXPECT_FALSE(hw.servo_fault_latched_);
    }
    void boundedSessionRecovery() {
        EXPECT_EQ(hw.retryServoSession("test transient"), 0);
        EXPECT_FALSE(hw.servo_fault_latched_);
        hw.servo_recovery_since_ -= std::chrono::seconds(2);
        EXPECT_EQ(hw.retryServoSession("test persistent"), -1);
    }
    void expiredSession() {
        ready();
        hw.rpc_client_ = std::make_shared<RpcClient>();
        hw.robot_name_ = "test";
        hw.servo_mode_start_ = true;
        hw.last_servo_attempt_ = std::chrono::steady_clock::now() - std::chrono::seconds(1);
        EXPECT_EQ(hw.Servoj({}), 0);
        EXPECT_FALSE(hw.servo_fault_latched_);
        EXPECT_FALSE(hw.servo_mode_start_);
        EXPECT_TRUE(hw.motion_command_paused_);
    }
    void recoverySynchronizesCommands() {
        ready();
        hw.actual_q_.assign(6, .25);
        std::fill(hw.aubo_position_commands_.begin(), hw.aubo_position_commands_.end(), 1.0);
        std::fill(hw.aubo_velocity_commands_.begin(), hw.aubo_velocity_commands_.end(), 1.0);
        hw.motion_command_paused_ = true;
        hw.position_controller_running_ = true;
        hw.velocity_controller_running_ = true;
        EXPECT_EQ(write(), hardware_interface::return_type::OK);
        for (double q : hw.aubo_position_commands_) EXPECT_DOUBLE_EQ(q, .25);
        for (double v : hw.aubo_velocity_commands_) EXPECT_DOUBLE_EQ(v, 0.0);
        EXPECT_FALSE(hw.motion_command_paused_);
    }
    void unsupportedVelocity() {
        ready();
        hw.velocity_controller_running_ = true;
        hw.last_motion_feedback_ -= std::chrono::seconds(2);
        EXPECT_EQ(write(), hardware_interface::return_type::OK);
        EXPECT_EQ(write(), hardware_interface::return_type::OK);
        EXPECT_FALSE(hw.servo_fault_latched_);
    }
    void loadA3Model() {
        std::ifstream file(A3_TEST_URDF);
        ASSERT_TRUE(file.is_open());
        hw.info_.original_xml.assign(std::istreambuf_iterator<char>(file), {});
        for (int i = 1; i <= 7; ++i) {
            hardware_interface::ComponentInfo joint;
            joint.name = "joint_link" + std::to_string(i);
            hw.info_.joints.push_back(std::move(joint));
        }
    }
    void enforceA3TcpGuardWithoutParameter() {
        loadA3Model();
        ASSERT_NO_THROW(hw.configureTcpGuard());
        ASSERT_TRUE(hw.tcp_kinematics_);
        ready();
        hw.position_controller_running_ = true;
        hw.last_tcp_feedback_ = std::chrono::steady_clock::now();
        hw.actual_TCP_speed_ = {1.2, 1.5, 0.0, 0.0, 0.0, 0.0};
        EXPECT_EQ(write(), hardware_interface::return_type::ERROR);
        EXPECT_EQ(hw.motion_execution_state_, 2.0);
        EXPECT_TRUE(hw.servo_fault_latched_);
    }
    void rejectA3WithoutMatchingChain() {
        loadA3Model();
        hw.info_.joints.back().name = "unrelated_joint";
        EXPECT_THROW(hw.configureTcpGuard(), std::invalid_argument);
    }
    void explicitlyDisableGuard() {
        loadA3Model();
        hw.info_.hardware_parameters["tcp_speed_limit_enabled"] = "false";
        ASSERT_NO_THROW(hw.configureTcpGuard());
        EXPECT_TRUE(hw.tcp_guard_disabled_);
        EXPECT_FALSE(hw.tcp_kinematics_);
    }
    void modelBasedBoundAtFlange() {
        loadA3Model();
        hw.info_.hardware_parameters["tcp_tool_offset_max_m"] = "0.0";
        ASSERT_NO_THROW(hw.configureTcpGuard());
        ASSERT_TRUE(hw.tcp_kinematics_);
        a3_tcp::Curve segment{1};
        segment.set_joint(0, 0, .02, .01);
        const double bound = hw.tcp_kinematics_->speed_bound(segment, .01, 2);
        EXPECT_GE(bound, 2.0 * .6288);
        EXPECT_LT(bound, 1.29);
        EXPECT_FALSE(a3_tcp::valid_tool_offset({.001, 0, 0, 0, 0, 0}, 0.0));
    }
    void queueFullCatchUpStaysWithinLimit() {
        loadA3Model();
        hw.info_.hardware_parameters["tcp_tool_offset_max_m"] = "0.0";
        ASSERT_NO_THROW(hw.configureTcpGuard());
        hw.control_period_s_ = 0.005;
        hw.servo_period_s_ = 0.005;
        hw.actual_q_copy_.assign(7, 0.0);

        const auto t0 = std::chrono::steady_clock::now();
        const double dq = 0.0085;  // ~1.07 m/s per 5 ms step; 2 steps over 5 ms > 2.1 m/s.
        std::vector<double> q1(7, 0.0), q2(7, 0.0), q3(7, 0.0), q4(7, 0.0);
        q1[0] = dq;
        q2[0] = 2.0 * dq;
        q3[0] = 3.0 * dq;
        q4[0] = 4.0 * dq;

        const std::vector<double> *sent = nullptr;
        ASSERT_TRUE(hw.checkAndLimitTcpCommand(q1, t0, sent));
        EXPECT_EQ(sent, &q1);
        hw.last_tcp_command_positions_ = *sent;
        hw.last_tcp_command_ = t0;

        // Cycle k+1: valid input, simulated QUEUE_FULL (last_tcp_command_ not updated).
        const auto t1 = t0 + std::chrono::milliseconds(5);
        ASSERT_TRUE(hw.checkAndLimitTcpCommand(q2, t1, sent));
        EXPECT_EQ(sent, &q2);

        // Cycle k+2: 2-step catch-up exceeds 1.9 m/s over 5 ms; must be bounded rather than faulting.
        const auto t2 = t1 + std::chrono::milliseconds(5);
        ASSERT_TRUE(hw.checkAndLimitTcpCommand(q3, t2, sent));
        ASSERT_NE(sent, nullptr);
        EXPECT_NE(sent, &q3);
        EXPECT_GT((*sent)[0], q1[0]);
        EXPECT_LT((*sent)[0], q3[0]);
        a3_tcp::Curve step{1};
        for (std::size_t i = 0; i < a3_tcp::joint_count; ++i)
            step.set_joint(i, q1[i], (*sent)[i], 0.005);
        EXPECT_LE(hw.tcp_kinematics_->speed_bound(step, 0.005, 2), a3_tcp::command_speed_mps);
        hw.last_tcp_command_positions_ = *sent;
        hw.last_tcp_command_ = t2;

        // Cycle k+3: catches up cleanly to q4 without exceeding the limit.
        const auto t3 = t2 + std::chrono::milliseconds(5);
        ASSERT_TRUE(hw.checkAndLimitTcpCommand(q4, t3, sent));
        EXPECT_EQ(sent, &q4);
    }
    void overspeedInputStillRejected() {
        loadA3Model();
        hw.info_.hardware_parameters["tcp_tool_offset_max_m"] = "0.0";
        ASSERT_NO_THROW(hw.configureTcpGuard());
        hw.control_period_s_ = 0.005;
        hw.servo_period_s_ = 0.005;
        hw.actual_q_copy_.assign(7, 0.0);

        const auto t0 = std::chrono::steady_clock::now();
        std::vector<double> q_jump(7, 0.0);
        q_jump[0] = 0.02;  // ~2.5 m/s over 5 ms.
        const std::vector<double> *sent = nullptr;
        EXPECT_FALSE(hw.checkAndLimitTcpCommand(q_jump, t0, sent));

        // Even after a QUEUE_FULL cycle, an overspeed controller jump must still be rejected.
        std::vector<double> q1(7, 0.0), q2(7, 0.0), q_bad(7, 0.0);
        q1[0] = 0.008;
        q2[0] = 0.016;
        q_bad[0] = 0.036;
        ASSERT_TRUE(hw.checkAndLimitTcpCommand(q1, t0, sent));
        hw.last_tcp_command_positions_ = *sent;
        hw.last_tcp_command_ = t0;
        const auto t1 = t0 + std::chrono::milliseconds(5);
        ASSERT_TRUE(hw.checkAndLimitTcpCommand(q2, t1, sent));
        const auto t2 = t1 + std::chrono::milliseconds(5);
        EXPECT_FALSE(hw.checkAndLimitTcpCommand(q_bad, t2, sent));
    }
    void staleTcpFeedbackPausesBeforeLatching() {
        loadA3Model();
        ASSERT_NO_THROW(hw.configureTcpGuard());
        ready();
        hw.position_controller_running_ = true;
        // Missing initial 50 Hz status frame pauses rather than faulting immediately.
        EXPECT_EQ(write(), hardware_interface::return_type::OK);
        EXPECT_TRUE(hw.motion_command_paused_);
        EXPECT_FALSE(hw.servo_fault_latched_);
        EXPECT_EQ(hw.motion_execution_state_, 1.0);
        // Transiently stale (>100 ms) TCP feedback also pauses.
        hw.last_tcp_feedback_ = std::chrono::steady_clock::now() - std::chrono::milliseconds(150);
        EXPECT_EQ(write(), hardware_interface::return_type::OK);
        EXPECT_FALSE(hw.servo_fault_latched_);
        // Sustained missing TCP feedback (>=1 s) latches a fault.
        hw.last_tcp_feedback_ = std::chrono::steady_clock::now() - std::chrono::seconds(2);
        EXPECT_EQ(write(), hardware_interface::return_type::ERROR);
        EXPECT_TRUE(hw.servo_fault_latched_);
    }
    void abortHoldFromPreviousCycleDoesNotFault() {
        loadA3Model();
        hw.info_.hardware_parameters["tcp_tool_offset_max_m"] = "0.0";
        ASSERT_NO_THROW(hw.configureTcpGuard());
        hw.control_period_s_ = 1.0 / 190.0;
        hw.servo_period_s_ = 1.0 / 190.0;

        // Cycle N: arm is moving near -1.75 rad while spline command is at -2.48 rad.
        const auto t0 = std::chrono::steady_clock::now();
        hw.actual_q_ = {-1.75, -0.52, -0.27, 0.98, 0.0, -0.02, -0.13};
        hw.actual_q_copy_ = hw.actual_q_;
        hw.last_tcp_command_positions_ = {-2.48, -0.75, -0.40, 1.39, 0.0, -0.04, -0.20};
        hw.last_tcp_input_positions_ = hw.last_tcp_command_positions_;
        hw.last_tcp_command_ = t0;
        hw.last_tcp_input_ = t0;

        // Cycle N+1: actual_q advances by ~0.0074 rad (>1e-3) before JTC applies
        // the hold pose captured on cycle N.
        const std::vector<double> hold_pose = hw.actual_q_copy_;
        hw.actual_q_[0] = -1.7574;
        hw.readActualQ();

        const auto t1 = t0 + std::chrono::microseconds(5263);
        const std::vector<double> *sent = nullptr;
        ASSERT_TRUE(hw.checkAndLimitTcpCommand(hold_pose, t1, sent));
        EXPECT_EQ(sent, &hold_pose);
        hw.last_tcp_command_positions_ = *sent;
        hw.last_tcp_command_ = t1;

        // Cycle N+2: continuing to hold that same pose stays at 0 m/s.
        hw.actual_q_[0] = -1.762;
        hw.readActualQ();
        const auto t2 = t1 + std::chrono::microseconds(5263);
        ASSERT_TRUE(hw.checkAndLimitTcpCommand(hold_pose, t2, sent));
        EXPECT_EQ(sent, &hold_pose);

        // An unrelated large jump matching neither current nor previous pose is still rejected.
        std::vector<double> bad_jump = hold_pose;
        bad_jump[0] -= 0.1;
        const auto t3 = t2 + std::chrono::microseconds(5263);
        EXPECT_FALSE(hw.checkAndLimitTcpCommand(bad_jump, t3, sent));
    }
};
TEST_F(AuboHardwareInterfaceRecoveryTest, SafetyStateResumesWithoutLatch) { safetyPause(); }
TEST_F(AuboHardwareInterfaceRecoveryTest, TransientFeedbackLossResumes) { feedbackPauseAndRecover(); }
TEST_F(AuboHardwareInterfaceRecoveryTest, SustainedFeedbackLossLatches) { sustainedFeedbackFailure(); }
TEST_F(AuboHardwareInterfaceRecoveryTest, SafetyResultsRequireFreshReadyFeedback) { safetyResultWaitsForNewFeedback(); }
TEST_F(AuboHardwareInterfaceRecoveryTest, FaultStateSurvivesErrorCleanup) { faultStatusSurvivesCleanup(); }
TEST_F(AuboHardwareInterfaceRecoveryTest, ReadExposesUnsafeStateBeforeControllerUpdate) { stateIsPublishedBeforeUpdate(); }
TEST_F(AuboHardwareInterfaceRecoveryTest, SessionRecoveryHasPersistentFailureBudget) { boundedSessionRecovery(); }
TEST_F(AuboHardwareInterfaceRecoveryTest, ExpiredSessionPausesWithoutLatch) { expiredSession(); }
TEST_F(AuboHardwareInterfaceRecoveryTest, RecoverySynchronizesCommands) { recoverySynchronizesCommands(); }
TEST_F(AuboHardwareInterfaceRecoveryTest, UnsupportedVelocityIsNonFatal) { unsupportedVelocity(); }
TEST_F(AuboHardwareInterfaceRecoveryTest, A3ModelEnablesFeedbackGuardWithoutParameter) {
    enforceA3TcpGuardWithoutParameter();
}
TEST_F(AuboHardwareInterfaceRecoveryTest, A3RejectsMismatchedKinematics) {
    rejectA3WithoutMatchingChain();
}
TEST_F(AuboHardwareInterfaceRecoveryTest, A3GuardCanBeExplicitlyDisabled) {
    explicitlyDisableGuard();
}
TEST_F(AuboHardwareInterfaceRecoveryTest, A3JacobianBoundsSingleJointFlangeSpeed) {
    modelBasedBoundAtFlange();
}
TEST_F(AuboHardwareInterfaceRecoveryTest, A3QueueFullStepCatchUpStaysWithinLimit) {
    queueFullCatchUpStaysWithinLimit();
}
TEST_F(AuboHardwareInterfaceRecoveryTest, A3OverspeedInputStillRejected) {
    overspeedInputStillRejected();
}
TEST_F(AuboHardwareInterfaceRecoveryTest, A3StaleTcpFeedbackPausesBeforeLatching) {
    staleTcpFeedbackPausesBeforeLatching();
}
TEST_F(AuboHardwareInterfaceRecoveryTest, A3AbortHoldFromPreviousCycleDoesNotFault) {
    abortHoldFromPreviousCycleDoesNotFault();
}
}  // namespace aubo_driver
