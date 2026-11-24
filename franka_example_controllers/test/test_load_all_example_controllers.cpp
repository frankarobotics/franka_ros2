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

#include "controller_manager/controller_manager.hpp"
#include "franka_example_controllers/mobile_fr3_duo/mobile_fr3_duo_joint_impedance_example_controller.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "hardware_interface/resource_manager.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "ros2_control_test_assets/descriptions.hpp"
#include "std_msgs/msg/bool.hpp"

class TestLoadControllers : public ::testing::Test {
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

  void expectControllerLoads(const std::string& controller_name, const std::string& plugin_name) {
    std::shared_ptr<rclcpp::Executor> executor =
        std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    rclcpp::Logger logger = rclcpp::get_logger("load_controller");

    controller_manager::ControllerManager cm(std::make_unique<hardware_interface::ResourceManager>(
                                                 ros2_control_test_assets::minimal_robot_urdf,
                                                 std::make_shared<rclcpp::Clock>(), logger),
                                             executor, "test_cm_" + controller_name);

    auto response = cm.load_controller(controller_name, plugin_name);

    ASSERT_NE(response, nullptr);
  }
};

TEST_F(TestLoadControllers, LoadsGravityCompensationExampleController) {
  expectControllerLoads("test_gravity_compensation_example_controller",
                        "franka_example_controllers/"
                        "GravityCompensationExampleController");
}

TEST_F(TestLoadControllers, LoadsJointImpedanceExampleController) {
  expectControllerLoads("test_joint_impedance_example_controller",
                        "franka_example_controllers/"
                        "JointImpedanceExampleController");
}

TEST_F(TestLoadControllers, LoadsFr3DuoJointImpedanceExampleController) {
  expectControllerLoads("test_fr3_duo_joint_impedance_example_controller",
                        "franka_example_controllers/"
                        "Fr3DuoJointImpedanceExampleController");
}

TEST_F(TestLoadControllers, LoadsMobileFr3DuoJointImpedanceExampleController) {
  expectControllerLoads("test_mobile_fr3_duo_joint_impedance_example_controller",
                        "franka_example_controllers/"
                        "MobileFr3DuoJointImpedanceExampleController");
}

TEST_F(TestLoadControllers, LoadsJointVelocityExampleController) {
  expectControllerLoads("test_joint_velocity_example_controller",
                        "franka_example_controllers/JointVelocityExampleController");
}

TEST_F(TestLoadControllers, LoadsJointPositionExampleController) {
  expectControllerLoads("test_joint_position_example_controller",
                        "franka_example_controllers/JointPositionExampleController");
}

TEST_F(TestLoadControllers, LoadsCartesianVelocityExampleController) {
  expectControllerLoads("test_cartesian_velocity_example_controller",
                        "franka_example_controllers/CartesianVelocityExampleController");
}

TEST_F(TestLoadControllers, LoadsCartesianPoseExampleController) {
  expectControllerLoads("test_cartesian_pose_example_controller",
                        "franka_example_controllers/CartesianPoseExampleController");
}

TEST_F(TestLoadControllers, LoadsJointImpedanceWithIkExampleController) {
  expectControllerLoads("test_joint_impedance_with_ik_example_controller",
                        "franka_example_controllers/"
                        "JointImpedanceWithIKExampleController");
}

TEST_F(TestLoadControllers, LoadsCartesianElbowExampleController) {
  expectControllerLoads("test_cartesian_elbow_example_controller",
                        "franka_example_controllers/CartesianElbowExampleController");
}

TEST_F(TestLoadControllers, LoadsCartesianOrientationExampleController) {
  expectControllerLoads("test_cartesian_orientation_example_controller",
                        "franka_example_controllers/"
                        "CartesianOrientationExampleController");
}

TEST_F(TestLoadControllers, LoadsElbowExampleController) {
  expectControllerLoads("test_elbow_example_controller",
                        "franka_example_controllers/ElbowExampleController");
}

TEST_F(TestLoadControllers, LoadsMoveToStartExampleController) {
  expectControllerLoads("test_move_to_start_example_controller",
                        "franka_example_controllers/MoveToStartExampleController");
}

TEST_F(TestLoadControllers, LoadsModelExampleController) {
  expectControllerLoads("test_model_example_controller",
                        "franka_example_controllers/ModelExampleController");
}

TEST_F(TestLoadControllers, LoadsGripperExampleController) {
  expectControllerLoads("test_gripper_example_controller",
                        "franka_example_controllers/GripperExampleController");
}

TEST_F(TestLoadControllers, LoadsCartesianImpedanceExampleController) {
  expectControllerLoads("test_cartesian_impedance_example_controller",
                        "franka_example_controllers/"
                        "CartesianImpedanceExampleController");
}

class TestMobileFr3DuoJointImpedanceLifecycle : public ::testing::Test {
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
};

TEST_F(TestMobileFr3DuoJointImpedanceLifecycle,
       MobileFr3DuoJointImpedanceOnDeactivateZerosVelocityAndAllowsReactivation) {
  auto controller =
      std::make_unique<franka_example_controllers::MobileFr3DuoJointImpedanceExampleController>();
  ASSERT_EQ(controller->init("test_mobile_fr3_duo_joint_impedance",
                             ros2_control_test_assets::minimal_robot_urdf, 1000, "",
                             rclcpp::NodeOptions()
                                 .allow_undeclared_parameters(true)
                                 .automatically_declare_parameters_from_overrides(true)),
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

  rclcpp::Node collision_pub_node("test_collision_publisher_node");
  auto collision_pub = collision_pub_node.create_publisher<std_msgs::msg::Bool>(
      "collision_detected", rclcpp::SensorDataQoS());

  constexpr std::array<const char*, 6> kBaseVelNames = {"vx", "vy", "vz", "wx", "wy", "wz"};
  std::array<double, 6> base_vel_commands = {1.0, -0.5, 0.2, 0.0, 0.0, 0.3};
  std::array<double, 14> arm_effort_commands{};
  std::array<double, 8> base_states{};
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
  state_handles.reserve(36);
  for (int i = 0; i < 4; ++i) {
    state_handles.emplace_back("tmrv0_2_joint_" + std::to_string(i),
                               hardware_interface::HW_IF_POSITION, &base_states[i * 2]);
    state_handles.emplace_back("tmrv0_2_joint_" + std::to_string(i),
                               hardware_interface::HW_IF_VELOCITY, &base_states[i * 2 + 1]);
  }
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

  // Simulate non-zero base velocity during control before deactivating.
  base_vel_commands = {0.25, -0.15, 0.0, 0.0, 0.0, 0.1};
  ASSERT_EQ(controller->on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  for (double cmd : base_vel_commands) {
    EXPECT_DOUBLE_EQ(cmd, 0.0);
  }
  controller->release_interfaces();

  // Re-assigning and re-activating in the same session must succeed cleanly
  // without duplicate-interface assertions inside FrankaCartesianVelocityInterface.
  assign_loaned_interfaces();
  ASSERT_EQ(controller->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  constexpr double kSentinelVelocity = 42.0;
  base_vel_commands.fill(kSentinelVelocity);
  ASSERT_EQ(controller->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(1.0)),
            controller_interface::return_type::OK);
  for (double cmd : base_vel_commands) {
    EXPECT_LT(cmd, 1.0);
  }
  base_vel_commands.fill(kSentinelVelocity);
  ASSERT_EQ(controller->on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  for (double cmd : base_vel_commands) {
    EXPECT_DOUBLE_EQ(cmd, 0.0);
  }
  controller->release_interfaces();
}
