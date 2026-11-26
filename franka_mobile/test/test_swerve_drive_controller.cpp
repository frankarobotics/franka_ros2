#include <gtest/gtest.h>

#include <Eigen/Dense>
#include <franka_mobile/detail/body_twist.hpp>
#include <franka_mobile/detail/swerve_command_limits.hpp>
#include <franka_mobile/swerve_drive_controller.hpp>
#include <hardware_interface/handle.hpp>
#include <hardware_interface/loaned_command_interface.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

static constexpr double kTol = 1e-9;
static constexpr double kTickDt = 0.001;
// At dpsi = 0.02 rad, sinc(dpsi/2) error is ~0.3 * 1.7e-5, well within 1e-4.
static constexpr double kArcTolerance = 1e-4;
static constexpr double kVelocityLimit = 2.0;
static constexpr double kAccelerationLimit = 1.0;
static constexpr double kOversizedCommand = 5.0;
static constexpr double kUnitStep = 1.0;

// Representative axis block: Linear::X, Linear::Y and Angular::Z share field names,
// so the makeSpeedLimiter mapping under test is identical for all three. Production
// (on_configure) instantiates the factory for each of them.
using AxisParameters = swerve_drive_controller::Params::Linear::X;

static AxisParameters makeVelocityOnlyAxis() {
  AxisParameters axis;
  axis.has_velocity_limits = true;
  axis.has_acceleration_limits = false;
  axis.has_jerk_limits = false;
  axis.min_velocity = -kVelocityLimit;
  axis.max_velocity = kVelocityLimit;
  return axis;
}

static AxisParameters makeAccelerationOnlyAxis() {
  AxisParameters axis;
  axis.has_velocity_limits = false;
  axis.has_acceleration_limits = true;
  axis.has_jerk_limits = false;
  axis.min_acceleration = -kAccelerationLimit;
  axis.max_acceleration = kAccelerationLimit;
  return axis;
}

class SwerveCommandLimitsTest : public ::testing::Test {
 protected:
  void SetUp() override {
    history_[0].setZero();
    history_[1].setZero();
  }

  void expectHistory(const Eigen::Vector3d& second_to_last, const Eigen::Vector3d& last) {
    EXPECT_NEAR(history_[0].x(), second_to_last.x(), kTol);
    EXPECT_NEAR(history_[0].y(), second_to_last.y(), kTol);
    EXPECT_NEAR(history_[0].z(), second_to_last.z(), kTol);
    EXPECT_NEAR(history_[1].x(), last.x(), kTol);
    EXPECT_NEAR(history_[1].y(), last.y(), kTol);
    EXPECT_NEAR(history_[1].z(), last.z(), kTol);
  }

  std::array<Eigen::Vector3d, 2> history_;
};

// ===========================================================================
// Command limiting with a non-positive update period
// ===========================================================================

TEST_F(SwerveCommandLimitsTest, WhenDtIsZeroAssertVelocityClampedOnAllAxes) {
  auto linear_x_limiter = franka_mobile::detail::makeSpeedLimiter(makeVelocityOnlyAxis());
  auto linear_y_limiter = franka_mobile::detail::makeSpeedLimiter(makeVelocityOnlyAxis());
  auto angular_z_limiter = franka_mobile::detail::makeSpeedLimiter(makeVelocityOnlyAxis());
  double command_x = kOversizedCommand, command_y = -kOversizedCommand,
         command_z = kOversizedCommand;

  franka_mobile::detail::applyCommandLimits(
      {&linear_x_limiter, &linear_y_limiter, &angular_z_limiter}, true,
      {command_x, command_y, command_z, history_}, 0.0);

  EXPECT_NEAR(command_x, kVelocityLimit, kTol);
  EXPECT_NEAR(command_y, -kVelocityLimit, kTol);
  EXPECT_NEAR(command_z, kVelocityLimit, kTol);
  expectHistory(Eigen::Vector3d::Zero(),
                Eigen::Vector3d(kVelocityLimit, -kVelocityLimit, kVelocityLimit));
}

TEST_F(SwerveCommandLimitsTest, WhenDtIsNegativeAssertVelocityClamped) {
  auto linear_x_limiter = franka_mobile::detail::makeSpeedLimiter(makeVelocityOnlyAxis());
  auto linear_y_limiter = franka_mobile::detail::makeSpeedLimiter(makeVelocityOnlyAxis());
  auto angular_z_limiter = franka_mobile::detail::makeSpeedLimiter(makeVelocityOnlyAxis());
  double command_x = kOversizedCommand, command_y = 0.0, command_z = 0.0;

  franka_mobile::detail::applyCommandLimits(
      {&linear_x_limiter, &linear_y_limiter, &angular_z_limiter}, true,
      {command_x, command_y, command_z, history_}, -0.01);

  EXPECT_NEAR(command_x, kVelocityLimit, kTol);
}

TEST_F(SwerveCommandLimitsTest, WhenDtIsNegativeWithAccelerationLimitsAssertPreviousHeld) {
  auto linear_x_limiter = franka_mobile::detail::makeSpeedLimiter(makeAccelerationOnlyAxis());
  auto linear_y_limiter = franka_mobile::detail::makeSpeedLimiter(makeAccelerationOnlyAxis());
  auto angular_z_limiter = franka_mobile::detail::makeSpeedLimiter(makeAccelerationOnlyAxis());
  double command_x = kOversizedCommand, command_y = 0.0, command_z = 0.0;

  franka_mobile::detail::applyCommandLimits(
      {&linear_x_limiter, &linear_y_limiter, &angular_z_limiter}, true,
      {command_x, command_y, command_z, history_}, -0.01);

  EXPECT_NEAR(command_x, 0.0, kTol);
  EXPECT_NEAR(command_y, 0.0, kTol);
  EXPECT_NEAR(command_z, 0.0, kTol);
}

TEST_F(SwerveCommandLimitsTest, WhenDtIsPositiveAssertVelocityClampedThroughFullLimiter) {
  auto linear_x_limiter = franka_mobile::detail::makeSpeedLimiter(makeVelocityOnlyAxis());
  auto linear_y_limiter = franka_mobile::detail::makeSpeedLimiter(makeVelocityOnlyAxis());
  auto angular_z_limiter = franka_mobile::detail::makeSpeedLimiter(makeVelocityOnlyAxis());
  double command_x = kOversizedCommand, command_y = 0.0, command_z = 0.0;

  franka_mobile::detail::applyCommandLimits(
      {&linear_x_limiter, &linear_y_limiter, &angular_z_limiter}, true,
      {command_x, command_y, command_z, history_}, 0.01);

  EXPECT_NEAR(command_x, kVelocityLimit, kTol);
}

// ===========================================================================
// Acceleration limiting needs a valid time step
// ===========================================================================

TEST_F(SwerveCommandLimitsTest, WhenDtIsPositiveAssertAccelerationLimited) {
  auto linear_x_limiter = franka_mobile::detail::makeSpeedLimiter(makeAccelerationOnlyAxis());
  auto linear_y_limiter = franka_mobile::detail::makeSpeedLimiter(makeAccelerationOnlyAxis());
  auto angular_z_limiter = franka_mobile::detail::makeSpeedLimiter(makeAccelerationOnlyAxis());
  double command_x = kOversizedCommand, command_y = 0.0, command_z = 0.0;

  franka_mobile::detail::applyCommandLimits(
      {&linear_x_limiter, &linear_y_limiter, &angular_z_limiter}, true,
      {command_x, command_y, command_z, history_}, kUnitStep);

  EXPECT_NEAR(command_x, kAccelerationLimit, kTol);
}

TEST_F(SwerveCommandLimitsTest, WhenDtIsZeroWithAccelerationOnlyLimitsAssertPreviousHeld) {
  auto linear_x_limiter = franka_mobile::detail::makeSpeedLimiter(makeAccelerationOnlyAxis());
  auto linear_y_limiter = franka_mobile::detail::makeSpeedLimiter(makeAccelerationOnlyAxis());
  auto angular_z_limiter = franka_mobile::detail::makeSpeedLimiter(makeAccelerationOnlyAxis());
  double command_x = kOversizedCommand, command_y = 0.0, command_z = 0.0;

  franka_mobile::detail::applyCommandLimits(
      {&linear_x_limiter, &linear_y_limiter, &angular_z_limiter}, true,
      {command_x, command_y, command_z, history_}, 0.0);

  EXPECT_NEAR(command_x, 0.0, kTol);
  expectHistory(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
}

TEST_F(SwerveCommandLimitsTest, WhenDtIsZeroWithNonzeroHistoryAssertPreviousHeld) {
  auto linear_x_limiter = franka_mobile::detail::makeSpeedLimiter(makeAccelerationOnlyAxis());
  auto linear_y_limiter = franka_mobile::detail::makeSpeedLimiter(makeAccelerationOnlyAxis());
  auto angular_z_limiter = franka_mobile::detail::makeSpeedLimiter(makeAccelerationOnlyAxis());
  history_[1] = Eigen::Vector3d(0.5, -0.5, 0.25);
  double command_x = kOversizedCommand, command_y = -kOversizedCommand,
         command_z = kOversizedCommand;

  franka_mobile::detail::applyCommandLimits(
      {&linear_x_limiter, &linear_y_limiter, &angular_z_limiter}, true,
      {command_x, command_y, command_z, history_}, 0.0);

  EXPECT_NEAR(command_x, 0.5, kTol);
  EXPECT_NEAR(command_y, -0.5, kTol);
  EXPECT_NEAR(command_z, 0.25, kTol);
}

// ===========================================================================
// History convention: [0] is second-to-last, [1] is last
// ===========================================================================

TEST_F(SwerveCommandLimitsTest, WhenLimitsDisabledAssertCommandsPassThroughAndHistoryShifts) {
  auto linear_x_limiter = franka_mobile::detail::makeSpeedLimiter(makeVelocityOnlyAxis());
  auto linear_y_limiter = franka_mobile::detail::makeSpeedLimiter(makeVelocityOnlyAxis());
  auto angular_z_limiter = franka_mobile::detail::makeSpeedLimiter(makeVelocityOnlyAxis());
  history_[0] = Eigen::Vector3d(1.0, 2.0, 3.0);
  history_[1] = Eigen::Vector3d(4.0, 5.0, 6.0);
  double command_x = 7.0, command_y = 8.0, command_z = 9.0;

  franka_mobile::detail::applyCommandLimits(
      {&linear_x_limiter, &linear_y_limiter, &angular_z_limiter}, false,
      {command_x, command_y, command_z, history_}, 0.5);

  EXPECT_NEAR(command_x, 7.0, kTol);
  EXPECT_NEAR(command_y, 8.0, kTol);
  EXPECT_NEAR(command_z, 9.0, kTol);
  expectHistory(Eigen::Vector3d(4.0, 5.0, 6.0), Eigen::Vector3d(7.0, 8.0, 9.0));
}

TEST_F(SwerveCommandLimitsTest, WhenLimitersAreMissingAssertCommandsPassThroughAndHistoryShifts) {
  double command_x = kOversizedCommand, command_y = 0.0, command_z = 0.0;

  franka_mobile::detail::applyCommandLimits({nullptr, nullptr, nullptr}, true,
                                            {command_x, command_y, command_z, history_}, 0.0);

  EXPECT_NEAR(command_x, kOversizedCommand, kTol);
  expectHistory(Eigen::Vector3d::Zero(), Eigen::Vector3d(kOversizedCommand, 0.0, 0.0));
}

TEST_F(SwerveCommandLimitsTest, WhenOneLimiterIsMissingAssertNoAxisLimitedAndHistoryShifts) {
  auto linear_y_limiter = franka_mobile::detail::makeSpeedLimiter(makeVelocityOnlyAxis());
  auto angular_z_limiter = franka_mobile::detail::makeSpeedLimiter(makeVelocityOnlyAxis());
  double command_x = kOversizedCommand, command_y = -kOversizedCommand,
         command_z = kOversizedCommand;

  franka_mobile::detail::applyCommandLimits({nullptr, &linear_y_limiter, &angular_z_limiter}, true,
                                            {command_x, command_y, command_z, history_}, 0.0);

  EXPECT_NEAR(command_x, kOversizedCommand, kTol);
  EXPECT_NEAR(command_y, -kOversizedCommand, kTol);
  EXPECT_NEAR(command_z, kOversizedCommand, kTol);
  expectHistory(Eigen::Vector3d::Zero(),
                Eigen::Vector3d(kOversizedCommand, -kOversizedCommand, kOversizedCommand));
}

TEST_F(SwerveCommandLimitsTest, WhenSecondUpdateRunsAssertHistoryFeedsLimiter) {
  auto linear_x_limiter = franka_mobile::detail::makeSpeedLimiter(makeAccelerationOnlyAxis());
  auto linear_y_limiter = franka_mobile::detail::makeSpeedLimiter(makeAccelerationOnlyAxis());
  auto angular_z_limiter = franka_mobile::detail::makeSpeedLimiter(makeAccelerationOnlyAxis());
  double command_x = kAccelerationLimit, command_y = 0.0, command_z = 0.0;

  franka_mobile::detail::applyCommandLimits(
      {&linear_x_limiter, &linear_y_limiter, &angular_z_limiter}, true,
      {command_x, command_y, command_z, history_}, kUnitStep);
  ASSERT_NEAR(command_x, kAccelerationLimit, kTol);

  command_x = kOversizedCommand;
  franka_mobile::detail::applyCommandLimits(
      {&linear_x_limiter, &linear_y_limiter, &angular_z_limiter}, true,
      {command_x, command_y, command_z, history_}, kUnitStep);

  EXPECT_NEAR(command_x, 2.0 * kAccelerationLimit, kTol);
  expectHistory(Eigen::Vector3d(kAccelerationLimit, 0.0, 0.0),
                Eigen::Vector3d(2.0 * kAccelerationLimit, 0.0, 0.0));
}

// ===========================================================================
// Closed-loop twist: the pose differenced into the base frame
// ===========================================================================

static Eigen::Quaterniond yawRotation(double yaw) {
  return Eigen::Quaterniond(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));
}

TEST(BodyTwistTest, WhenTurnedAQuarterAndTranslatingAssertBodyTwistIsInBaseFrame) {
  // Heading +90°: base +x is odom +y and base +y is odom -x.
  const Eigen::Vector3d twist = franka_mobile::detail::bodyTwist(
      Eigen::Vector3d(1.0, 2.0, 0.0), yawRotation(M_PI_2),
      Eigen::Vector3d(1.0 - 0.00025, 2.0 + 0.0005, 0.0), yawRotation(M_PI_2), kTickDt);
  EXPECT_NEAR(twist.x(), 0.5, kTol);
  EXPECT_NEAR(twist.y(), 0.25, kTol);
  EXPECT_NEAR(twist.z(), 0.0, kTol);
}

TEST(BodyTwistTest, WhenDrivingAnArcAssertTwistIsRecovered) {
  // Pure math check: a constant body twist v over a finite duration moves the base by
  // R(yaw0) * integral_0^T R(wz t) dt * v, exercising the sinc(dpsi/2) mid-heading approximation.
  constexpr double kArcDuration = 0.02;
  const Eigen::Vector3d expected(0.3, -0.2, 1.0);
  const double yaw0 = 2.5, turn = expected.z() * kArcDuration;
  const Eigen::Vector2d step =
      Eigen::Rotation2Dd(yaw0) *
      Eigen::Vector2d(std::sin(turn) * expected.x() - (1.0 - std::cos(turn)) * expected.y(),
                      (1.0 - std::cos(turn)) * expected.x() + std::sin(turn) * expected.y()) /
      expected.z();
  const Eigen::Vector3d p0(-0.4, 0.7, 0.0);
  const Eigen::Vector3d twist = franka_mobile::detail::bodyTwist(
      p0, yawRotation(yaw0), p0 + Eigen::Vector3d(step.x(), step.y(), 0.0),
      yawRotation(yaw0 + turn), kArcDuration);
  EXPECT_NEAR(twist.x(), expected.x(), kArcTolerance);
  EXPECT_NEAR(twist.y(), expected.y(), kArcTolerance);
  EXPECT_NEAR(twist.z(), expected.z(), kTol);
}

TEST(BodyTwistTest, WhenHeadingCrossesPiAssertTurnIsTheShortWay) {
  const Eigen::Vector3d p(0.0, 0.0, 0.0);
  const Eigen::Vector3d twist = franka_mobile::detail::bodyTwist(
      p, yawRotation(M_PI - 0.0005), p, yawRotation(-M_PI + 0.0005), kTickDt);
  EXPECT_NEAR(twist.z(), 1.0, kTol);
}

TEST(BodyTwistTest, WhenQuaternionSignFlipsAssertTwistIsUnchanged) {
  const Eigen::Vector3d p0(0.5, -0.3, 0.0);
  const Eigen::Vector3d p1(0.5 + 0.001, -0.3 + 0.002, 0.0);
  const Eigen::Quaterniond q0 = yawRotation(1.2);
  const Eigen::Quaterniond q1 = yawRotation(1.201);
  const Eigen::Quaterniond neg_q0(-q0.coeffs());
  const Eigen::Quaterniond neg_q1(-q1.coeffs());

  const Eigen::Vector3d baseline = franka_mobile::detail::bodyTwist(p0, q0, p1, q1, kTickDt);
  const Eigen::Vector3d flipped_end = franka_mobile::detail::bodyTwist(p0, q0, p1, neg_q1, kTickDt);
  const Eigen::Vector3d flipped_start =
      franka_mobile::detail::bodyTwist(p0, neg_q0, p1, q1, kTickDt);
  const Eigen::Vector3d flipped_both =
      franka_mobile::detail::bodyTwist(p0, neg_q0, p1, neg_q1, kTickDt);

  for (const auto& candidate : {flipped_end, flipped_start, flipped_both}) {
    EXPECT_NEAR(candidate.x(), baseline.x(), kTol);
    EXPECT_NEAR(candidate.y(), baseline.y(), kTol);
    EXPECT_NEAR(candidate.z(), baseline.z(), kTol);
  }
}

TEST(ClosedLoopTwistTest, WhenReseededAssertFirstUpdateReturnsZeroTwist) {
  franka_mobile::detail::ClosedLoopTwist differentiator;
  const Eigen::Vector3d initial =
      differentiator.update(Eigen::Vector3d(1.0, 2.0, 0.0), yawRotation(0.5), kTickDt);
  EXPECT_NEAR(initial.x(), 0.0, kTol);
  EXPECT_NEAR(initial.y(), 0.0, kTol);
  EXPECT_NEAR(initial.z(), 0.0, kTol);

  differentiator.reseed();
  const Eigen::Vector3d after_reseed =
      differentiator.update(Eigen::Vector3d(10.0, -5.0, 0.0), yawRotation(1.5), kTickDt);
  EXPECT_NEAR(after_reseed.x(), 0.0, kTol);
  EXPECT_NEAR(after_reseed.y(), 0.0, kTol);
  EXPECT_NEAR(after_reseed.z(), 0.0, kTol);
}

TEST(ClosedLoopTwistTest, WhenUpdatedAfterSeedAssertBodyTwistReturned) {
  franka_mobile::detail::ClosedLoopTwist differentiator;
  const Eigen::Vector3d p0(1.0, 2.0, 0.0);
  const Eigen::Vector3d p1(1.0 - 0.00025, 2.0 + 0.0005, 0.0);
  const Eigen::Quaterniond heading = yawRotation(M_PI_2);

  differentiator.reseed();
  ASSERT_EQ(differentiator.update(p0, heading, kTickDt), Eigen::Vector3d::Zero());

  const Eigen::Vector3d twist = differentiator.update(p1, heading, kTickDt);
  EXPECT_NEAR(twist.x(), 0.5, kTol);
  EXPECT_NEAR(twist.y(), 0.25, kTol);
  EXPECT_NEAR(twist.z(), 0.0, kTol);
}

TEST(ClosedLoopTwistTest, WhenPoseReadIsSkippedAssertElapsedTimeAccumulatesWithoutSpike) {
  franka_mobile::detail::ClosedLoopTwist differentiator;
  const Eigen::Quaterniond heading = yawRotation(M_PI_2);
  const Eigen::Vector3d step_per_tick(-0.00025, 0.0005, 0.0);
  const Eigen::Vector3d p0(1.0, 2.0, 0.0);

  // Skips before seeding are ignored.
  differentiator.skip(kTickDt);
  ASSERT_EQ(differentiator.update(p0, heading, kTickDt), Eigen::Vector3d::Zero());

  // Two missed pose reads accumulate 2 * kTickDt so the next valid read divides by 3 * kTickDt.
  differentiator.skip(kTickDt);
  differentiator.skip(kTickDt);
  differentiator.skip(-kTickDt);  // non-positive skipped dt ignored
  const Eigen::Vector3d p3 = p0 + 3.0 * step_per_tick;
  const Eigen::Vector3d after_skip = differentiator.update(p3, heading, kTickDt);
  EXPECT_NEAR(after_skip.x(), 0.5, kTol);
  EXPECT_NEAR(after_skip.y(), 0.25, kTol);
  EXPECT_NEAR(after_skip.z(), 0.0, kTol);

  // Subsequent normal tick uses only kTickDt (pending_dt_ was cleared).
  const Eigen::Vector3d p4 = p3 + step_per_tick;
  const Eigen::Vector3d next = differentiator.update(p4, heading, kTickDt);
  EXPECT_NEAR(next.x(), 0.5, kTol);
  EXPECT_NEAR(next.y(), 0.25, kTol);
  EXPECT_NEAR(next.z(), 0.0, kTol);
}

TEST(ClosedLoopTwistTest, WhenDtIsNonPositiveAssertZeroTwistAndBaselineAdvancesWithoutSpike) {
  franka_mobile::detail::ClosedLoopTwist differentiator;
  const Eigen::Quaterniond heading = yawRotation(M_PI_2);
  const Eigen::Vector3d step_per_tick(-0.00025, 0.0005, 0.0);
  const Eigen::Vector3d p0(1.0, 2.0, 0.0);
  const Eigen::Vector3d p_zero_dt(4.0, -2.0, 0.0);
  const Eigen::Vector3d p_neg_dt(9.0, -4.0, 0.0);

  differentiator.reseed();
  ASSERT_EQ(differentiator.update(p0, heading, kTickDt), Eigen::Vector3d::Zero());

  differentiator.skip(kTickDt);
  const Eigen::Vector3d zero_dt_twist = differentiator.update(p_zero_dt, heading, 0.0);
  EXPECT_NEAR(zero_dt_twist.x(), 0.0, kTol);
  EXPECT_NEAR(zero_dt_twist.y(), 0.0, kTol);
  EXPECT_NEAR(zero_dt_twist.z(), 0.0, kTol);

  const Eigen::Vector3d negative_dt_twist = differentiator.update(p_neg_dt, heading, -kTickDt);
  EXPECT_NEAR(negative_dt_twist.x(), 0.0, kTol);
  EXPECT_NEAR(negative_dt_twist.y(), 0.0, kTol);
  EXPECT_NEAR(negative_dt_twist.z(), 0.0, kTol);

  // Next positive-dt tick differences from p_neg_dt over kTickDt without spiking from p0.
  const Eigen::Vector3d recovered =
      differentiator.update(p_neg_dt + step_per_tick, heading, kTickDt);
  EXPECT_NEAR(recovered.x(), 0.5, kTol);
  EXPECT_NEAR(recovered.y(), 0.25, kTol);
  EXPECT_NEAR(recovered.z(), 0.0, kTol);
}

// ===========================================================================
// Controller-level ~/odom publication (closed loop)
// ===========================================================================

static std::string minimalTwoWheelUrdf(const std::string& base_link) {
  std::ostringstream urdf;
  urdf << "<?xml version=\"1.0\"?><robot name=\"test_swerve\">" << "<link name=\"" << base_link
       << "\"/>" << "<link name=\"wheel_1\"><collision><geometry>"
       << "<cylinder radius=\"0.1\" length=\"0.05\"/></geometry></collision></link>"
       << "<link name=\"wheel_2\"><collision><geometry>"
       << "<cylinder radius=\"0.1\" length=\"0.05\"/></geometry></collision></link>"
       << "<joint name=\"wheel_1_joint\" type=\"fixed\">" << "<parent link=\"" << base_link
       << "\"/><child link=\"wheel_1\"/>" << "<origin xyz=\"0.3 0.2 0\" rpy=\"0 0 0\"/></joint>"
       << "<joint name=\"wheel_2_joint\" type=\"fixed\">" << "<parent link=\"" << base_link
       << "\"/><child link=\"wheel_2\"/>" << "<origin xyz=\"-0.3 -0.2 0\" rpy=\"0 0 0\"/></joint>"
       << "</robot>";
  return urdf.str();
}

static void writePoseMatrix(const Eigen::Vector3d& p,
                            const Eigen::Quaterniond& q,
                            std::array<double, 16>& storage) {
  Eigen::Map<Eigen::Matrix<double, 4, 4, Eigen::ColMajor>> mat(storage.data());
  mat.setIdentity();
  mat.block<3, 3>(0, 0) = q.toRotationMatrix();
  mat.block<3, 1>(0, 3) = p;
}

TEST(SwerveDriveControllerOdomTest,
     WhenClosedLoopUpdatesCrossPublishBoundaryAssertFramesBaseTwistAndReseed) {
  const std::string kOdomFrame = "custom_odom";
  const std::string kBaseFrame = "custom_base_link";
  const std::string kControllerName = "test_swerve_odom_controller";

  rclcpp::NodeOptions options;
  options.parameter_overrides({
      rclcpp::Parameter("odom_frame_id", kOdomFrame),
      rclcpp::Parameter("base_link_frame_id", kBaseFrame),
      rclcpp::Parameter("odom_open_loop", false),
      rclcpp::Parameter("enable_odom_nav", true),
      rclcpp::Parameter("enable_odom_tf", false),
      rclcpp::Parameter("publish_limited_velocity", false),
      rclcpp::Parameter("wheel_1_link_name", "wheel_1"),
      rclcpp::Parameter("wheel_2_link_name", "wheel_2"),
  });

  auto controller = std::make_unique<franka_mobile::SwerveDriveController>();
  ASSERT_EQ(controller->init(kControllerName, minimalTwoWheelUrdf(kBaseFrame), 1000, "", options),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller->on_configure(rclcpp_lifecycle::State()),
            controller_interface::CallbackReturn::SUCCESS);
  auto exported_refs = controller->export_reference_interfaces();
  ASSERT_EQ(exported_refs.size(), 6U);

  const std::string odom_topic = "/" + kControllerName + "/odom";
  auto sub_node = std::make_shared<rclcpp::Node>("test_swerve_odom_sub");
  std::vector<nav_msgs::msg::Odometry> received;
  auto sub = sub_node->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, rclcpp::SystemDefaultsQoS(),
      [&received](const nav_msgs::msg::Odometry::SharedPtr msg) { received.push_back(*msg); });

  std::array<double, 16> pose_storage{};
  std::array<double, 6> vel_cmd_storage{};
  constexpr std::array<const char*, 6> kVelNames = {"vx", "vy", "vz", "wx", "wy", "wz"};

  std::vector<hardware_interface::StateInterface> state_handles;
  state_handles.reserve(16);
  for (size_t i = 0; i < 16; ++i) {
    state_handles.emplace_back(std::to_string(i), "cartesian_pose_state", &pose_storage[i]);
  }
  std::vector<hardware_interface::CommandInterface> cmd_handles;
  cmd_handles.reserve(6);
  for (size_t i = 0; i < kVelNames.size(); ++i) {
    cmd_handles.emplace_back(kVelNames[i], "cartesian_velocity", &vel_cmd_storage[i]);
  }

  auto assign_interfaces = [&]() {
    std::vector<hardware_interface::LoanedCommandInterface> cmd_ifs;
    cmd_ifs.reserve(cmd_handles.size());
    for (auto& handle : cmd_handles) {
      cmd_ifs.emplace_back(handle);
    }
    std::vector<hardware_interface::LoanedStateInterface> state_ifs;
    state_ifs.reserve(state_handles.size());
    for (auto& handle : state_handles) {
      state_ifs.emplace_back(handle);
    }
    controller->assign_interfaces(std::move(cmd_ifs), std::move(state_ifs));
  };

  auto spin_until = [&](const auto& predicate) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!predicate() && std::chrono::steady_clock::now() < deadline) {
      rclcpp::spin_some(controller->get_node()->get_node_base_interface());
      rclcpp::spin_some(sub_node);
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  };

  // Wait for bidirectional DDS discovery between the controller's ~/odom publisher and subscriber.
  spin_until([&]() {
    return sub->get_publisher_count() >= 1U &&
           controller->get_node()->count_subscribers(odom_topic) >= 1U;
  });
  ASSERT_GE(sub->get_publisher_count(), 1U);
  ASSERT_GE(controller->get_node()->count_subscribers(odom_topic), 1U);

  // Heading +90°: base +x is odom +y and base +y is odom -x.
  const Eigen::Quaterniond heading = yawRotation(M_PI_2);
  const Eigen::Vector3d step_per_tick(-0.00025, 0.0005, 0.0);
  Eigen::Vector3d pose(1.0, 2.0, 0.0);
  writePoseMatrix(pose, heading, pose_storage);

  assign_interfaces();
  ASSERT_EQ(controller->on_activate(rclcpp_lifecycle::State()),
            controller_interface::CallbackReturn::SUCCESS);

  const rclcpp::Duration tick = rclcpp::Duration::from_seconds(kTickDt);
  const int64_t base_ns = 1'000'000'000LL;  // 1.0 s

  // Tick 0 initializes publish timestamp and publishes the activation seed (zero twist).
  // Wait for delivery before the next publish so RealtimePublisher's single-slot lock is free.
  ASSERT_EQ(controller->update(rclcpp::Time(base_ns, RCL_ROS_TIME), tick),
            controller_interface::return_type::OK);
  spin_until([&]() { return received.size() >= 1U; });
  ASSERT_GE(received.size(), 1U);

  // Ticks 1..21 advance past the 50 Hz (20 ms) publish boundary at steady base-frame twist.
  for (int i = 1; i <= 21; ++i) {
    pose += step_per_tick;
    writePoseMatrix(pose, heading, pose_storage);
    const rclcpp::Time stamp(base_ns + static_cast<int64_t>(i) * 1'000'000LL, RCL_ROS_TIME);
    ASSERT_EQ(controller->update(stamp, tick), controller_interface::return_type::OK);
  }

  spin_until([&]() { return received.size() >= 2U; });
  ASSERT_GE(received.size(), 2U);

  const auto& seed_msg = received[0];
  EXPECT_EQ(seed_msg.header.frame_id, kOdomFrame);
  EXPECT_EQ(seed_msg.child_frame_id, kBaseFrame);
  EXPECT_NEAR(seed_msg.twist.twist.linear.x, 0.0, kTol);
  EXPECT_NEAR(seed_msg.twist.twist.linear.y, 0.0, kTol);
  EXPECT_NEAR(seed_msg.twist.twist.angular.z, 0.0, kTol);

  const auto& moving_msg = received[1];
  EXPECT_EQ(moving_msg.header.frame_id, kOdomFrame);
  EXPECT_EQ(moving_msg.child_frame_id, kBaseFrame);
  EXPECT_NEAR(moving_msg.twist.twist.linear.x, 0.5, kTol);
  EXPECT_NEAR(moving_msg.twist.twist.linear.y, 0.25, kTol);
  EXPECT_NEAR(moving_msg.twist.twist.angular.z, 0.0, kTol);

  // Deactivate, jump pose while inactive, reactivate, and verify reseed does not spike twist.
  ASSERT_EQ(controller->on_deactivate(rclcpp_lifecycle::State()),
            controller_interface::CallbackReturn::SUCCESS);
  controller->release_interfaces();

  writePoseMatrix(Eigen::Vector3d(50.0, -30.0, 0.0), yawRotation(1.2), pose_storage);
  assign_interfaces();
  ASSERT_EQ(controller->on_activate(rclcpp_lifecycle::State()),
            controller_interface::CallbackReturn::SUCCESS);

  const rclcpp::Time reactivate_stamp(2'000'000'000LL, RCL_ROS_TIME);
  ASSERT_EQ(controller->update(reactivate_stamp, tick), controller_interface::return_type::OK);

  const size_t expected_after_reactivate = received.size() + 1;
  spin_until([&]() { return received.size() >= expected_after_reactivate; });
  ASSERT_GE(received.size(), expected_after_reactivate);

  const auto& reseed_msg = received.back();
  EXPECT_EQ(reseed_msg.header.frame_id, kOdomFrame);
  EXPECT_EQ(reseed_msg.child_frame_id, kBaseFrame);
  EXPECT_NEAR(reseed_msg.twist.twist.linear.x, 0.0, kTol);
  EXPECT_NEAR(reseed_msg.twist.twist.linear.y, 0.0, kTol);
  EXPECT_NEAR(reseed_msg.twist.twist.angular.z, 0.0, kTol);

  ASSERT_EQ(controller->on_deactivate(rclcpp_lifecycle::State()),
            controller_interface::CallbackReturn::SUCCESS);
  controller->release_interfaces();
}

// ===========================================================================
// main
// ===========================================================================

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
