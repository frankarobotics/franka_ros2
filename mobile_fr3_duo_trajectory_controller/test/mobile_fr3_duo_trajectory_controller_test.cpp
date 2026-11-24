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
