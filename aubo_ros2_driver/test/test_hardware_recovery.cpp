#include "aubo_hardware_interface.h"
#include <gtest/gtest.h>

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
    void externalFreedrive() {
        using Clock = std::chrono::steady_clock;
        using Result = hardware_interface::return_type;
        ready();
        hw.monitor_running_ = true;
        hw.position_controller_running_ = true;
        hw.servo_mode_start_ = true;
        hw.aubo_position_commands_.fill(1.0);
        hw.actual_q_.assign(6, .25);
        const auto old_query = Clock::now();
        hw.checkModeAfterRejection();
        hw.recordFreedrive(false, old_query);  // Pre-rejection response arrives late.
        EXPECT_EQ(write(), Result::OK);
        EXPECT_FALSE(hw.servo_mode_start_);
        EXPECT_TRUE(hw.motion_command_paused_);
        hw.servo_recovery_since_ = Clock::now() - std::chrono::seconds(2);
        hw.recordFreedrive(true, Clock::now());
        hw.read(rclcpp::Time(0), rclcpp::Duration::from_seconds(.01));
        EXPECT_DOUBLE_EQ(hw.handguide_enabled_state_, 1.0);
        EXPECT_DOUBLE_EQ(hw.motion_execution_state_, 1.0);
        EXPECT_DOUBLE_EQ(hw.actual_q_copy_[0], .25);
        EXPECT_EQ(write(), Result::OK);
        EXPECT_EQ(hw.servo_recovery_since_, Clock::time_point{});
        hw.recordFreedrive(false, Clock::now());
        ready();
        EXPECT_EQ(write(), Result::OK);
        EXPECT_TRUE(hw.freedrive_rearm_);  // Old controller still claims the arm.
        hardware_interface::ComponentInfo joint;
        joint.name = "shoulder_joint";
        hw.info_.joints = {joint};
        const std::vector<std::string> arm{"shoulder_joint/position"};
        EXPECT_EQ(hw.prepare_command_mode_switch(arm, {}), Result::ERROR);
        EXPECT_EQ(hw.perform_command_mode_switch({}, arm), Result::OK);
        hw.joint_velocity_[0] = .25;
        EXPECT_EQ(write(), Result::OK);
        EXPECT_EQ(hw.stationary_since_, Clock::time_point{});
        hw.joint_velocity_[0] = 0.0;
        ready();
        EXPECT_EQ(write(), Result::OK);
        EXPECT_TRUE(hw.freedrive_rearm_);
        hw.stationary_since_ -= std::chrono::milliseconds(110);
        ready();
        EXPECT_EQ(write(), Result::OK);
        EXPECT_FALSE(hw.freedrive_rearm_);
        EXPECT_EQ(hw.prepare_command_mode_switch(arm, {}), Result::OK);
        for (auto q : hw.aubo_position_commands_) EXPECT_DOUBLE_EQ(q, .25);
    }
    void buttonRearm(bool stopped = false, bool pendant = false) {
        using Clock = std::chrono::steady_clock;
        using Result = hardware_interface::return_type;
        ready();
        hw.monitor_running_ = true;
        hw.position_controller_running_ = true;
        hw.last_status_feedback_ = Clock::now();
        using Source = AuboHardwareInterface::RearmSource;
        if (pendant) {
            hw.recordFreedrive(false, Clock::now(), true);
            hw.recordFreedrive(false, Clock::now(), false);
            hw.pendant_press_ -= std::chrono::milliseconds(800);
            hw.recordFreedrive(true, Clock::now(), false);
            ASSERT_EQ(hw.rearm_source_, Source::Pendant);
        } else {
            hw.recordToolButton(true, Clock::now());
            hw.recordFreedrive(true, Clock::now(), true);
            ASSERT_EQ(hw.rearm_source_, Source::Flange);
        }
        EXPECT_EQ(write(), Result::OK);
        hw.actual_q_.assign(6, .45);
        if (pendant) hw.recordFreedrive(true, Clock::now(), true);
        else hw.recordToolButton(false, Clock::now());
        hw.recordFreedrive(false, Clock::now(), true);
        hw.last_status_feedback_ = Clock::now();
        hw.recordFreedrive(false, Clock::now(), true);
        ready();
        if (stopped) {
            hw.position_controller_running_ = false;
            EXPECT_EQ(write(), Result::OK);
            hw.stationary_since_ -= std::chrono::milliseconds(110);
            ready();
            EXPECT_EQ(write(), Result::OK);
            EXPECT_FALSE(hw.position_controller_running_);
            EXPECT_FALSE(hw.freedrive_rearm_);
            return;
        }
        EXPECT_EQ(write(), Result::OK);
        EXPECT_EQ(hw.stationary_since_, Clock::time_point{});  // No JTC acknowledgement yet.
        hw.jtc_hold_ack_ = 1.0;
        EXPECT_EQ(write(), Result::OK);
        EXPECT_NE(hw.stationary_since_, Clock::time_point{});
        EXPECT_DOUBLE_EQ(hw.jtc_hold_ack_, 0.0);
        EXPECT_EQ(write(), Result::OK);
        EXPECT_EQ(hw.stationary_since_, Clock::time_point{});  // Cannot reuse an old acknowledgement.
        hw.jtc_hold_ack_ = 1.0;
        EXPECT_EQ(write(), Result::OK);
        hw.stationary_since_ -= std::chrono::milliseconds(110);
        hw.jtc_hold_ack_ = 1.0;
        ready();
        EXPECT_EQ(write(), Result::OK);
        EXPECT_FALSE(hw.freedrive_rearm_);
        EXPECT_TRUE(hw.position_controller_running_);
        for (double q : hw.aubo_position_commands_) EXPECT_DOUBLE_EQ(q, .45);
    }
    void repeatedFlange(bool confirmed) {
        using Clock = std::chrono::steady_clock;
        using Source = AuboHardwareInterface::RearmSource;
        using namespace std::chrono_literals;
        ready();
        hw.monitor_running_ = true;
        hw.position_controller_running_ = true;
        hw.last_status_feedback_ = Clock::now();
        hw.recordToolButton(true, Clock::now());
        hw.recordFreedrive(true, Clock::now(), true);
        hw.recordToolButton(false, Clock::now());
        hw.recordFreedrive(false, Clock::now(), true);
        ASSERT_EQ(hw.rearm_source_, Source::Flange);

        // R1: the next RPC sample already reports Freedrive again.
        hw.freedrive_entry_ -= 50ms;
        hw.button_released_ -= 50ms;
        hw.freedrive_exit_ -= 50ms;
        hw.stationary_since_ = hw.freedrive_exit_;
        if (confirmed) hw.recordToolButton(true, Clock::now());
        hw.recordFreedrive(true, Clock::now(), true);
        EXPECT_EQ(hw.rearm_source_, confirmed ? Source::Flange : Source::Manual);
        EXPECT_EQ(hw.stationary_since_, Clock::time_point{});
        hw.recordFreedrive(false, Clock::now(), true);
        hw.last_status_feedback_ = Clock::now();
        hw.recordFreedrive(false, Clock::now(), true);
        hw.jtc_hold_ack_ = 1.0;
        ready();
        write();
        EXPECT_EQ(hw.stationary_since_, Clock::time_point{});
        EXPECT_TRUE(hw.freedrive_rearm_);
        if (!confirmed) return;

        hw.recordToolButton(false, Clock::now());
        hw.last_status_feedback_ = Clock::now();
        hw.jtc_hold_ack_ = 1.0;
        ready();
        write();
        ASSERT_NE(hw.stationary_since_, Clock::time_point{});
        EXPECT_TRUE(hw.freedrive_rearm_);
        hw.stationary_since_ -= 110ms;
        hw.jtc_hold_ack_ = 1.0;
        ready();
        write();
        EXPECT_FALSE(hw.freedrive_rearm_);
    }
    void ambiguousPendant() {
        using Source = AuboHardwareInterface::RearmSource;
        auto poll = [&](bool manual, std::optional<bool> enabled) {
            hw.recordFreedrive(manual, std::chrono::steady_clock::now(), enabled);
        };
        hw.position_controller_running_ = true;
        poll(false, false);  // Already pressed on startup.
        poll(true, false);
        EXPECT_EQ(hw.rearm_source_, Source::Manual);
        poll(false, true);
        hw.freedrive_rearm_ = false;
        poll(true, false);
        ASSERT_EQ(hw.rearm_source_, Source::Pendant);
        poll(true, std::nullopt);
        poll(false, true);
        EXPECT_EQ(hw.rearm_source_, Source::Manual);
        hw.freedrive_rearm_ = false;
        hw.last_status_feedback_ = std::chrono::steady_clock::now();
        hw.recordToolButton(true, std::chrono::steady_clock::now());
        poll(true, false);  // Both sources active.
        EXPECT_EQ(hw.rearm_source_, Source::Manual);
    }
    void manualFeedbackLoss() {
        ready();
        hw.monitor_running_ = true;
        hw.position_controller_running_ = true;
        hw.recordFreedrive(true, std::chrono::steady_clock::now());
        hw.last_motion_feedback_ -= std::chrono::seconds(2);
        EXPECT_EQ(write(), hardware_interface::return_type::ERROR);
        EXPECT_TRUE(hw.servo_fault_latched_);
    }
    void missingMode() {
        ready();
        hw.monitor_running_ = true;
        hw.position_controller_running_ = true;
        hw.recordFreedrive(false, std::chrono::steady_clock::now() - std::chrono::milliseconds(300));
        EXPECT_EQ(write(), hardware_interface::return_type::OK);
        EXPECT_TRUE(hw.motion_command_paused_);
        hw.mode_sample_ -= std::chrono::seconds(1);
        EXPECT_EQ(write(), hardware_interface::return_type::ERROR);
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
        hw.aubo_position_commands_.fill(1.0);
        hw.aubo_velocity_commands_.fill(1.0);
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
};
TEST_F(AuboHardwareInterfaceRecoveryTest, ExternalFreedriveRequiresRearm) { externalFreedrive(); }
TEST_F(AuboHardwareInterfaceRecoveryTest, FlangeButtonResumesHoldingJtc) { buttonRearm(); }
TEST_F(AuboHardwareInterfaceRecoveryTest, RepeatedFlangeRequiresNewReleaseAndHold) { repeatedFlange(true); }
TEST_F(AuboHardwareInterfaceRecoveryTest, ReentryWithoutNewPressStaysManual) { repeatedFlange(false); }
TEST_F(AuboHardwareInterfaceRecoveryTest, FlangeReleaseDoesNotStartStoppedJtc) { buttonRearm(true); }
TEST_F(AuboHardwareInterfaceRecoveryTest, PendantResumesHoldingJtc) { buttonRearm(false, true); }
TEST_F(AuboHardwareInterfaceRecoveryTest, PendantDoesNotStartStoppedJtc) { buttonRearm(true, true); }
TEST_F(AuboHardwareInterfaceRecoveryTest, AmbiguousPendantRequiresManualRearm) { ambiguousPendant(); }
TEST_F(AuboHardwareInterfaceRecoveryTest, FreedriveDoesNotMaskRtdeLoss) { manualFeedbackLoss(); }
TEST_F(AuboHardwareInterfaceRecoveryTest, StaleModeBlocksMotionThenFaults) { missingMode(); }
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
}  // namespace aubo_driver
