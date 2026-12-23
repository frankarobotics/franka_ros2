// Copyright (c) 2026 Franka Robotics GmbH
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>
#include <array>
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "mobile_fr3_duo_trajectory_controller/mapping.hpp"
#include "mobile_fr3_duo_trajectory_controller/mobile_fr3_duo_trajectory_controller.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "ros2_control_test_assets/descriptions.hpp"

class MobileFR3DuoTrajectoryControllerTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite() {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  void SetUp() override {}
};

TEST_F(MobileFR3DuoTrajectoryControllerTest,
       givenJointNamesWhenSubstringContainedThenCorrectIndicesReturned) {
  const std::vector<std::string> joint_names = {
      "left_joint2", "left_joint1", "bottom_fr3_joint2", "bottom_fr3_joint1", "bottom_fr3_joint5",
  };
  const std::vector<std::string> substrings = {"bottom", "joint1"};

  size_t i =
      mobile_fr3_duo_trajectory_controller::findElementWithSubstrings(joint_names, substrings);
  size_t expected_index = 3;
  ASSERT_EQ(i, expected_index);
}

TEST_F(MobileFR3DuoTrajectoryControllerTest,
       givenJointNamesWhenNoElementsContainSubstringsThenThrowsError) {
  const std::vector<std::string> joint_names = {
      "left_joint2", "left_joint1", "bottom_fr3_joint2", "bottom_fr3_joint1", "bottom_fr3_joint5",
  };
  const std::vector<std::string> substrings = {"top", "joint1"};

  ASSERT_THROW(
      { mobile_fr3_duo_trajectory_controller::findElementWithSubstrings(joint_names, substrings); },
      std::runtime_error);
}

TEST_F(MobileFR3DuoTrajectoryControllerTest,
       givenJointNamesWhenStringMatchesThenReturnsCorrectIndex) {
  const std::vector<std::string> joint_names = {
      "left_joint2", "planar_thetario", "planar_theta", "bottom_fr3_joint1", "bottom_fr3_joint5",
  };
  const std::string joint_name = "planar_theta";

  size_t i = mobile_fr3_duo_trajectory_controller::findMatchingElement(joint_names, joint_name);

  size_t expected_index = 2;
  ASSERT_EQ(i, expected_index);
}

TEST_F(MobileFR3DuoTrajectoryControllerTest,
       givenJointNamesWhenStringMatchesNoElementThenThrowsError) {
  const std::vector<std::string> joint_names = {
      "left_joint2", "planar_yfff", "planar_theta", "bottom_fr3_joint1", "bottom_fr3_joint5",
  };
  const std::string joint_name = "planar_y";

  ASSERT_THROW(
      { mobile_fr3_duo_trajectory_controller::findMatchingElement(joint_names, joint_name); },
      std::runtime_error);
}

TEST_F(MobileFR3DuoTrajectoryControllerTest, givenJointNamesWhenGetStateMapThenAsExpected) {
  const std::vector<std::string> joint_names = {
      "bottom_fr3_joint1", "left_joint1", "bottom_fr3_joint2", "bottom_fr3_joint5", "left_joint2"};
  const std::vector<std::string> arm_prefixes = {"left"};
  std::map<std::pair<size_t, size_t>, size_t> expected_joint_map = {{{0, 0}, 1}, {{0, 1}, 4}};
  std::map<std::pair<size_t, size_t>, size_t> joint_map =
      mobile_fr3_duo_trajectory_controller::getJointStateMap(joint_names, arm_prefixes);

  ASSERT_EQ(joint_map, expected_joint_map);
};

TEST_F(MobileFR3DuoTrajectoryControllerTest, givenJointNamesWhenGetArmMapThenAsExpected) {
  const std::vector<std::string> joint_names = {
      "bottom_fr3_joint1", "left_joint1",       "left_joint3",
      "bottom_fr3_joint5", "left_fr3_joint2",   "left_joint4",
      "left_joint5",       "left_fr3v2_joint6", "left_joint7"};
  std::array<size_t, 7> expected_arm_map = {1, 4, 2, 5, 6, 7, 8};

  std::array<size_t, 7> arm_map =
      mobile_fr3_duo_trajectory_controller::getArmJointMap(joint_names, "left");

  ASSERT_EQ(arm_map, expected_arm_map);
};

TEST_F(MobileFR3DuoTrajectoryControllerTest, givenMissingJoint6WhenGetArmMapThenThrowsError) {
  const std::vector<std::string> joint_names = {
      "bottom_fr3_joint1", "left_joint1", "left_joint3", "bottom_fr3_joint5",
      "left_fr3_joint2",   "left_joint4", "left_joint5", "left_joint7"};

  ASSERT_THROW(
      { mobile_fr3_duo_trajectory_controller::getArmJointMap(joint_names, "left"); },
      std::runtime_error);
};

TEST_F(MobileFR3DuoTrajectoryControllerTest, givenJointNamesWhenGetMobileBaseMapThenAsExpected) {
  const std::vector<std::string> all_joint_names = {
      "bottom_fr3_joint1", "left_joint1",  "left_joint3", "bottom_fr3_joint5", "planar_y",
      "left_joint4",       "planar_theta", "left_joint6", "planar_x"};

  const std::array<std::string, 3> base_joint_names = {"planar_x", "planar_theta", "planar_y"};
  std::array<size_t, 3> expected_mobile_base_map = {8, 6, 4};

  std::array<size_t, 3> mobile_base_map =
      mobile_fr3_duo_trajectory_controller::getMobileBaseJointMap(all_joint_names,
                                                                  base_joint_names);

  ASSERT_EQ(mobile_base_map, expected_mobile_base_map);
};

TEST_F(MobileFR3DuoTrajectoryControllerTest,
       givenMisspelledPlanarThetaWhenGetMobileBaseMapThenThrowsError) {
  const std::vector<std::string> all_joint_names = {
      "bottom_fr3_joint1", "left_joint1",     "left_joint3", "bottom_fr3_joint5", "planar_y",
      "left_joint4",       "planar_thetasss", "left_joint6", "planar_x"};

  const std::array<std::string, 3> base_joint_names = {"planar_x", "planar_theta", "planar_y"};

  ASSERT_THROW(
      {
        mobile_fr3_duo_trajectory_controller::getMobileBaseJointMap(all_joint_names,
                                                                    base_joint_names);
      },
      std::runtime_error);
};

TEST_F(MobileFR3DuoTrajectoryControllerTest, givenJointNamesWhenSortThenExpectedOrder) {
  std_msgs::msg::Header header;
  auto trajectory = std::make_shared<trajectory_msgs::msg::JointTrajectory>();

  trajectory->header = header;
  trajectory->joint_names = {"joint3", "joint1", "joint4"};

  trajectory_msgs::msg::JointTrajectoryPoint p0;
  p0.positions = {3.0, 1.0, 4.0};
  p0.velocities = {3.0, 1.0, 4.0};
  p0.accelerations = {3.0, 1.0, 4.0};
  p0.effort = {3.0, 1.0, 4.0};
  p0.time_from_start.sec = 0;
  p0.time_from_start.nanosec = 1;

  trajectory_msgs::msg::JointTrajectoryPoint p1;
  p1.positions = {3.1, 1.1, 4.1};
  p1.velocities = {3.1, 1.1, 4.1};
  p1.accelerations = {3.1, 1.1, 4.1};
  p1.effort = {3.1, 1.1, 4.1};
  p1.time_from_start.sec = 1;
  p1.time_from_start.nanosec = 1;

  trajectory_msgs::msg::JointTrajectoryPoint p2;
  p2.positions = {3.2, 1.2, 4.2};
  p2.velocities = {3.2, 1.2, 4.2};
  p2.accelerations = {3.2, 1.2, 4.2};
  p2.effort = {3.2, 1.2, 4.2};
  p2.time_from_start.sec = 2;
  p2.time_from_start.nanosec = 1;

  trajectory->points = {p0, p1, p2};

  const std::vector<std::string> local_joint_names = {"joint1", "joint3", "joint4"};

  mobile_fr3_duo_trajectory_controller::sortToLocalJointOrder(trajectory, local_joint_names);

  auto expected_trajectory = std::make_shared<trajectory_msgs::msg::JointTrajectory>();
  expected_trajectory->header = header;
  expected_trajectory->joint_names = local_joint_names;

  trajectory_msgs::msg::JointTrajectoryPoint e0;
  e0.positions = {1.0, 3.0, 4.0};
  e0.velocities = {1.0, 3.0, 4.0};
  e0.accelerations = {1.0, 3.0, 4.0};
  e0.effort = {1.0, 3.0, 4.0};
  e0.time_from_start.sec = 0;
  e0.time_from_start.nanosec = 1;

  trajectory_msgs::msg::JointTrajectoryPoint e1;
  e1.positions = {1.1, 3.1, 4.1};
  e1.velocities = {1.1, 3.1, 4.1};
  e1.accelerations = {1.1, 3.1, 4.1};
  e1.effort = {1.1, 3.1, 4.1};
  e1.time_from_start.sec = 1;
  e1.time_from_start.nanosec = 1;

  trajectory_msgs::msg::JointTrajectoryPoint e2;
  e2.positions = {1.2, 3.2, 4.2};
  e2.velocities = {1.2, 3.2, 4.2};
  e2.accelerations = {1.2, 3.2, 4.2};
  e2.effort = {1.2, 3.2, 4.2};
  e2.time_from_start.sec = 2;
  e2.time_from_start.nanosec = 1;

  expected_trajectory->points = {e0, e1, e2};

  ASSERT_EQ(trajectory->points.size(), expected_trajectory->points.size());

  for (size_t i = 0; i < trajectory->points.size(); ++i) {
    ASSERT_EQ(trajectory->points[i].positions, expected_trajectory->points[i].positions);
    ASSERT_EQ(trajectory->points[i].velocities, expected_trajectory->points[i].velocities);
    ASSERT_EQ(trajectory->points[i].accelerations, expected_trajectory->points[i].accelerations);
    ASSERT_EQ(trajectory->points[i].effort, expected_trajectory->points[i].effort);
    ASSERT_EQ(trajectory->points[i].time_from_start.sec,
              expected_trajectory->points[i].time_from_start.sec);
    ASSERT_EQ(trajectory->points[i].time_from_start.nanosec,
              expected_trajectory->points[i].time_from_start.nanosec);
  }
};

TEST_F(MobileFR3DuoTrajectoryControllerTest,
       givenActiveControllerWhenDeactivatedAndReactivatedThenZerosBaseVelocityAndAssignsCleanly) {
  const std::vector<std::string> joints = {
      "planar_x",           "planar_y",           "planar_theta",       "left_fr3v2_joint1",
      "left_fr3v2_joint2",  "left_fr3v2_joint3",  "left_fr3v2_joint4",  "left_fr3v2_joint5",
      "left_fr3v2_joint6",  "left_fr3v2_joint7",  "right_fr3v2_joint1", "right_fr3v2_joint2",
      "right_fr3v2_joint3", "right_fr3v2_joint4", "right_fr3v2_joint5", "right_fr3v2_joint6",
      "right_fr3v2_joint7"};

  auto controller =
      std::make_unique<mobile_fr3_duo_trajectory_controller::MobileFR3DuoTrajectoryController>();
  ASSERT_EQ(controller->init("test_full_body_controller",
                             ros2_control_test_assets::minimal_robot_urdf, 1000, "",
                             rclcpp::NodeOptions()
                                 .allow_undeclared_parameters(true)
                                 .automatically_declare_parameters_from_overrides(true)
                                 .parameter_overrides({rclcpp::Parameter("joints", joints)})),
            controller_interface::return_type::OK);

  controller->get_node()->set_parameter(
      {"k_gains", std::vector<double>{24.0, 24.0, 24.0, 24.0, 10.0, 6.0, 2.0}});
  controller->get_node()->set_parameter(
      {"d_gains", std::vector<double>{2.0, 2.0, 2.0, 1.0, 1.0, 1.0, 0.5}});
  controller->get_node()->set_parameter(
      {"robot_prefixes", std::vector<std::string>{"", "left", "right"}});
  controller->get_node()->set_parameter(
      {"robot_types", std::vector<std::string>{"tmrv0_2", "fr3v2", "fr3v2"}});
  controller->get_node()->set_parameter(
      {"cartesian_velocity_interface_prefix", std::string("swerve_drive_controller/")});

  ASSERT_EQ(controller->on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);

  constexpr std::array<const char*, 6> kBaseVelNames = {"vx", "vy", "vz", "wx", "wy", "wz"};
  std::array<double, 6> base_vel_commands = {1.0, -0.5, 0.2, 0.0, 0.0, 0.3};
  std::array<double, 14> arm_effort_commands{};
  std::array<double, 28> arm_states{};

  std::vector<hardware_interface::CommandInterface> command_handles;
  command_handles.reserve(20);
  for (size_t i = 0; i < kBaseVelNames.size(); ++i) {
    command_handles.emplace_back(std::string("swerve_drive_controller/") + kBaseVelNames[i],
                                 "cartesian_velocity", &base_vel_commands[i]);
  }
  for (int arm = 0; arm < 2; ++arm) {
    const std::string arm_prefix = (arm == 0) ? "left" : "right";
    for (int j = 1; j <= 7; ++j) {
      command_handles.emplace_back(arm_prefix + "_fr3v2_joint" + std::to_string(j),
                                   hardware_interface::HW_IF_EFFORT,
                                   &arm_effort_commands[arm * 7 + (j - 1)]);
    }
  }

  std::vector<hardware_interface::StateInterface> state_handles;
  state_handles.reserve(28);
  for (int arm = 0; arm < 2; ++arm) {
    const std::string arm_prefix = (arm == 0) ? "left" : "right";
    for (int j = 1; j <= 7; ++j) {
      const size_t base_idx = static_cast<size_t>(arm * 14 + (j - 1) * 2);
      state_handles.emplace_back(arm_prefix + "_fr3v2_joint" + std::to_string(j),
                                 hardware_interface::HW_IF_POSITION, &arm_states[base_idx]);
      state_handles.emplace_back(arm_prefix + "_fr3v2_joint" + std::to_string(j),
                                 hardware_interface::HW_IF_VELOCITY, &arm_states[base_idx + 1]);
    }
  }

  auto assign_loaned_interfaces = [&]() {
    std::vector<hardware_interface::LoanedCommandInterface> command_ifs;
    command_ifs.reserve(command_handles.size());
    for (auto& handle : command_handles) {
      command_ifs.emplace_back(handle);
    }
    std::vector<hardware_interface::LoanedStateInterface> state_ifs;
    state_ifs.reserve(state_handles.size());
    for (auto& handle : state_handles) {
      state_ifs.emplace_back(handle);
    }
    controller->assign_interfaces(std::move(command_ifs), std::move(state_ifs));
  };

  assign_loaned_interfaces();
  ASSERT_EQ(controller->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);

  base_vel_commands = {0.25, -0.15, 0.0, 0.0, 0.0, 0.1};
  ASSERT_EQ(controller->on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  for (double cmd : base_vel_commands) {
    EXPECT_DOUBLE_EQ(cmd, 0.0);
  }
  controller->release_interfaces();

  assign_loaned_interfaces();
  ASSERT_EQ(controller->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  base_vel_commands = {0.4, 0.2, 0.0, 0.0, 0.0, -0.1};
  ASSERT_EQ(controller->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
            controller_interface::return_type::OK);
  for (double cmd : base_vel_commands) {
    EXPECT_DOUBLE_EQ(cmd, 0.0);
  }

  base_vel_commands = {0.3, -0.1, 0.0, 0.0, 0.0, 0.2};
  ASSERT_EQ(controller->on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  for (double cmd : base_vel_commands) {
    EXPECT_DOUBLE_EQ(cmd, 0.0);
  }
  controller->release_interfaces();
}

class MobileFR3DuoTrajectoryControllerCancelTest : public MobileFR3DuoTrajectoryControllerTest {
 protected:
  using FollowJTrajAction = control_msgs::action::FollowJointTrajectory;

  void SetUp() override {
    joints_ = {"planar_x", "planar_y", "planar_theta"};
    for (const std::string arm : {"left", "right"}) {
      for (int j = 1; j <= 7; ++j) {
        joints_.push_back(arm + "_fr3v2_joint" + std::to_string(j));
      }
    }
    ASSERT_EQ(
        controller_.init(
            "test_cancel_controller", ros2_control_test_assets::minimal_robot_urdf, 1000, "",
            rclcpp::NodeOptions()
                .allow_undeclared_parameters(true)
                .automatically_declare_parameters_from_overrides(true)
                .parameter_overrides(
                    {{"joints", joints_},
                     {"k_gains", std::vector<double>{24.0, 24.0, 24.0, 24.0, 10.0, 6.0, 2.0}},
                     {"d_gains", std::vector<double>{2.0, 2.0, 2.0, 1.0, 1.0, 1.0, 0.5}},
                     {"robot_prefixes", std::vector<std::string>{"", "left", "right"}},
                     {"robot_types", std::vector<std::string>{"tmrv0_2", "fr3v2", "fr3v2"}}})),
        controller_interface::return_type::OK);
    ASSERT_EQ(controller_.on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);

    const std::vector<std::string> base = {"vx", "vy", "vz", "wx", "wy", "wz"};
    command_handles_.reserve(commands_.size());
    state_handles_.reserve(states_.size());
    for (size_t i = 0; i < base.size(); ++i) {
      command_handles_.emplace_back(base[i], "cartesian_velocity", &commands_[i]);
    }
    for (size_t i = 0; i < 14; ++i) {
      const std::string& joint = joints_[i + 3];
      command_handles_.emplace_back(joint, hardware_interface::HW_IF_EFFORT, &commands_[i + 6]);
      state_handles_.emplace_back(joint, hardware_interface::HW_IF_POSITION, &states_[2 * i]);
      state_handles_.emplace_back(joint, hardware_interface::HW_IF_VELOCITY, &states_[2 * i + 1]);
    }
    std::vector<hardware_interface::LoanedCommandInterface> loaned_commands;
    std::vector<hardware_interface::LoanedStateInterface> loaned_states;
    for (auto& handle : command_handles_) {
      loaned_commands.emplace_back(handle);
    }
    for (auto& handle : state_handles_) {
      loaned_states.emplace_back(handle);
    }
    controller_.assign_interfaces(std::move(loaned_commands), std::move(loaned_states));
    ASSERT_EQ(controller_.on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);

    client_node_ = std::make_shared<rclcpp::Node>("test_cancel_client");
    client_ = rclcpp_action::create_client<FollowJTrajAction>(
        client_node_, "test_cancel_controller/follow_joint_trajectory");
    executor_.add_node(controller_.get_node()->get_node_base_interface());
    executor_.add_node(client_node_);
    ASSERT_TRUE(client_->wait_for_action_server(std::chrono::seconds(20)));
  }

  void TearDown() override { controller_.on_deactivate(rclcpp_lifecycle::State()); }

  /// Drive forward at 0.5 m/s for 10 s while joint 1 of the left arm turns to 0.5 rad
  FollowJTrajAction::Goal driveGoal() const {
    FollowJTrajAction::Goal goal;
    goal.trajectory.joint_names = joints_;
    for (int second = 1; second <= 10; ++second) {
      trajectory_msgs::msg::JointTrajectoryPoint point;
      point.positions.assign(joints_.size(), 0.0);
      point.velocities.assign(joints_.size(), 0.0);
      point.positions[0] = 0.5 * second;
      point.velocities[0] = second < 10 ? 0.5 : 0.0;
      point.positions[3] = 0.05 * second;
      point.velocities[3] = second < 10 ? 0.05 : 0.0;
      point.time_from_start.sec = second;
      goal.trajectory.points.push_back(point);
    }
    return goal;
  }

  void update(int milliseconds) {
    for (int i = 0; i < milliseconds; ++i) {
      time_ += rclcpp::Duration::from_seconds(0.001);
      ASSERT_EQ(controller_.update(time_, rclcpp::Duration::from_seconds(0.001)),
                controller_interface::return_type::OK);
    }
  }

  std::vector<std::string> joints_;
  std::array<double, 20> commands_{};  // six base velocities, then seven torques for each arm
  std::array<double, 28> states_{};
  std::vector<hardware_interface::CommandInterface> command_handles_;
  std::vector<hardware_interface::StateInterface> state_handles_;
  mobile_fr3_duo_trajectory_controller::MobileFR3DuoTrajectoryController controller_;
  rclcpp::Node::SharedPtr client_node_;
  rclcpp_action::Client<FollowJTrajAction>::SharedPtr client_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Time time_{1, 0};
};

TEST_F(MobileFR3DuoTrajectoryControllerCancelTest,
       givenRobotDriving_whenGoalCanceled_thenBaseStopsAndArmsHold) {
  constexpr auto kTimeout = std::chrono::seconds(10);
  auto goal_future = client_->async_send_goal(driveGoal());
  ASSERT_EQ(executor_.spin_until_future_complete(goal_future, kTimeout),
            rclcpp::FutureReturnCode::SUCCESS);
  auto goal_handle = goal_future.get();
  ASSERT_TRUE(goal_handle);
  auto result_future = client_->async_get_result(goal_handle);

  update(2000);
  EXPECT_NEAR(commands_[0], 0.5, 0.01) << "The base should drive before the cancel";
  const double arm_torque = commands_[6];
  EXPECT_GT(arm_torque, 0.0);

  auto cancel_future = client_->async_cancel_goal(goal_handle);
  ASSERT_EQ(executor_.spin_until_future_complete(cancel_future, kTimeout),
            rclcpp::FutureReturnCode::SUCCESS);
  ASSERT_EQ(executor_.spin_until_future_complete(result_future, kTimeout),
            rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_EQ(result_future.get().code, rclcpp_action::ResultCode::CANCELED);

  for (int i = 0; i < 100; ++i) {
    update(10);
    ASSERT_DOUBLE_EQ(commands_[0], 0.0) << "The base drives on after the cancel";
    ASSERT_DOUBLE_EQ(commands_[6], arm_torque) << "The left arm does not hold after the cancel";
  }
}
