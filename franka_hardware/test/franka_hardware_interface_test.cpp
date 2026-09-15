// Copyright (c) 2023 Franka Robotics GmbH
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

#include <gmock/gmock.h>
#include <algorithm>
#include <array>
#include <condition_variable>
#include <exception>
#include <future>
#include <mutex>
#include <rclcpp/rclcpp.hpp>

#include <franka_hardware/franka_hardware_interface.hpp>
#include <franka_hardware/model.hpp>
#include <franka_hardware/robot.hpp>

#include <hardware_interface/component_parser.hpp>
#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/system.hpp>
#include <hardware_interface/types/hardware_component_params.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>

#include "franka/errors.h"
#include "franka/exception.h"
#include "franka/robot_state.h"

#include <franka_msgs/srv/set_cartesian_stiffness.hpp>
#include <franka_msgs/srv/set_force_torque_collision_behavior.hpp>
#include <franka_msgs/srv/set_full_collision_behavior.hpp>
#include <franka_msgs/srv/set_joint_stiffness.hpp>
#include <franka_msgs/srv/set_load.hpp>
#include <franka_msgs/srv/set_stiffness_frame.hpp>
#include <franka_msgs/srv/set_tcp_frame.hpp>

#include "franka_hardware_mocks/franka_hardware_robot_mock.hpp"
#include "test_utils.hpp"

#include <thread>

using namespace std::chrono_literals;

static constexpr size_t kStateInterfaceSize = 48;  // 7*3 (pos/vel/eff) + robot_state
                                                   // + robot_model + pose(16) + elbow(2)
                                                   // + robot_time(1) + F/T sensor(6)
static constexpr size_t kStateInterfaceSizeWithoutSensor = 42;  // same without F/T sensor(6)
// Index of joint_reflex in franka::Errors' bool array (errors.h field order).
static constexpr size_t kJointReflexErrorIndex = 6;

auto makeRobotStateWithJointReflexError() -> franka::RobotState {
  std::array<bool, 41> error_flags{};
  error_flags.at(kJointReflexErrorIndex) = true;
  franka::RobotState robot_state;
  robot_state.current_errors = franka::Errors(error_flags);
  return robot_state;
}

class TestableFrankaHardwareInterface : public franka_hardware::FrankaHardwareInterface {
 public:
  using franka_hardware::FrankaHardwareInterface::FrankaHardwareInterface;
  using franka_hardware::FrankaHardwareInterface::getActiveMode;
};

class FrankaHardwareInterfaceTest : public ::testing::TestWithParam<std::string> {
 public:
  auto SetUp() -> void override {
    auto urdf_string = readFileToString(TEST_CASE_DIRECTORY + robot_type + ".urdf");
    auto parsed_hardware_infos = hardware_interface::parse_control_resources_from_urdf(urdf_string);
    auto number_of_expected_hardware_components = 1;

    ASSERT_EQ(parsed_hardware_infos.size(), number_of_expected_hardware_components);

    default_hardware_info = parsed_hardware_infos[0];
    InitializeHardwareComponent(default_hardware_info);
  }

  // Wraps a fresh FrankaHardwareInterface(default_mock_robot, robot_type) in
  // hardware_interface::System, as the real resource_manager does, and exports interfaces
  // exactly once. This is required before read()/write() are called: they now look values up by
  // name (set_state()/get_command()) instead of writing through an aliased raw pointer, and that
  // lookup only works once on_export_*_interfaces() has run - and must only be exported once,
  // since each export call builds fresh interface objects.
  auto InitializeHardwareComponent(const hardware_interface::HardwareInfo& hardware_info)
      -> rclcpp_lifecycle::State {
    hardware_interface::HardwareComponentParams params;
    params.hardware_info = hardware_info;
    params.clock = std::make_shared<rclcpp::Clock>();
    params.logger = rclcpp::get_logger("franka_hardware_interface_test");

    hw_ = std::make_unique<hardware_interface::System>(std::move(franka_driver_));
    const auto state = hw_->initialize(params);
    if (state.id() == lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED) {
      exported_state_interfaces_ = hw_->export_state_interfaces();
      exported_command_interfaces_ = hw_->export_command_interfaces();
    }
    return state;
  }

 protected:
  std::string robot_type{"fr3"};
  std::shared_ptr<MockRobot> default_mock_robot = std::make_shared<MockRobot>();
  hardware_interface::HardwareInfo default_hardware_info;

  // franka_driver_ is moved into hw_ in InitializeHardwareComponent(). default_franka_hardware_interface
  // stays a valid reference to the same object afterwards (now owned by hw_), so every existing
  // call site below that calls a method directly on it (bypassing the wrapper's own
  // lifecycle-state gating, same as before this migration) keeps working unchanged.
  std::unique_ptr<TestableFrankaHardwareInterface> franka_driver_ =
      std::make_unique<TestableFrankaHardwareInterface>(default_mock_robot, robot_type);
  TestableFrankaHardwareInterface& default_franka_hardware_interface = *franka_driver_;
  std::unique_ptr<hardware_interface::System> hw_;
  std::vector<hardware_interface::StateInterface::ConstSharedPtr> exported_state_interfaces_;
  std::vector<hardware_interface::CommandInterface::SharedPtr> exported_command_interfaces_;
  MockModel mock_model_;

  auto readAndExportStates(const franka::RobotState& robot_state = franka::RobotState{})
      -> std::vector<hardware_interface::StateInterface::ConstSharedPtr>& {
    EXPECT_CALL(*default_mock_robot, readOnce()).WillOnce(testing::Return(robot_state));
    EXPECT_CALL(*default_mock_robot, getModel()).WillOnce(testing::Return(&mock_model_));
    auto time = rclcpp::Time(0);
    auto duration = rclcpp::Duration(0, 0);
    EXPECT_EQ(default_franka_hardware_interface.read(time, duration),
              hardware_interface::return_type::OK);
    return exported_state_interfaces_;
  }

  static auto assertExportedJointStatesMatch(
      std::vector<hardware_interface::StateInterface::ConstSharedPtr>& states,
      const std::string& robot_type_name,
      const franka::RobotState& expected) -> void {
    auto find_state = [&states](const std::string& name) {
      return std::find_if(states.begin(), states.end(),
                          [&name](const auto& state) { return state->get_name() == name; });
    };
    for (size_t joint_index = 0; joint_index < k_number_of_joints; ++joint_index) {
      const std::string joint_name =
          robot_type_name + "_" + k_joint_name + std::to_string(joint_index + 1);

      auto position = find_state(joint_name + "/" + k_position_controller);
      ASSERT_NE(position, states.end()) << "Missing: " << joint_name << "/position";
      EXPECT_NEAR((*position)->get_optional().value_or(-1.0), expected.q.at(joint_index), k_EPS);

      auto velocity = find_state(joint_name + "/" + k_velocity_controller);
      ASSERT_NE(velocity, states.end()) << "Missing: " << joint_name << "/velocity";
      EXPECT_NEAR((*velocity)->get_optional().value_or(-1.0), expected.dq.at(joint_index), k_EPS);

      auto effort = find_state(joint_name + "/" + k_effort_controller);
      ASSERT_NE(effort, states.end()) << "Missing: " << joint_name << "/effort";
      EXPECT_NEAR((*effort)->get_optional().value_or(-1.0), expected.tau_J.at(joint_index), k_EPS);
    }
  }

  /* Helper function to get the response of a service */
  template <typename service_client_type,
            typename service_request_type,
            typename service_response_type>
  auto get_param_service_response(
      std::function<void(std::shared_ptr<MockRobot> mock_robot)> mock_function,
      const std::string& service_name,
      service_response_type& response) -> void;
};

template <typename service_client_type,
          typename service_request_type,
          typename service_response_type>
auto FrankaHardwareInterfaceTest::get_param_service_response(
    std::function<void(std::shared_ptr<MockRobot> mock_robot)> mock_function,
    const std::string& service_name,
    service_response_type& response) -> void {
  mock_function(default_mock_robot);

  auto node = rclcpp::Node::make_shared("test_node");

  auto client = node->create_client<service_client_type>(service_name);
  auto request = std::make_shared<service_request_type>();

  RCLCPP_INFO(node->get_logger(), "created request");

  if (!client->wait_for_service(20s)) {
    ASSERT_TRUE(false) << "service not available after waiting";
  }

  auto result = client->async_send_request(request);
  if (rclcpp::spin_until_future_complete(node, result) != rclcpp::FutureReturnCode::SUCCESS) {
    FAIL();
  }

  // Response will be checked on the calling function. Because we can't use ASSERT in a non-void
  // function
  response = *result.get();
}

// These two tests only care about on_init()'s own return value, so they run it on a fresh,
// standalone driver instead of the fixture's default_franka_hardware_interface - that one has
// already been through a full initialize()+export() via hw_ in SetUp(), and on_init() rebuilds
// info_.joints/gpios-derived interface maps unconditionally; calling it a second time with a
// different (or even the same) HardwareInfo on an already-exported component is not a supported
// sequence and segfaults, independent of this migration's own changes.
TEST_F(FrankaHardwareInterfaceTest, givenUnsupportedURDFVersion_thenReturnError) {
  auto urdf_string =
      readFileToString(TEST_CASE_DIRECTORY + robot_type + "_unsupported_version.urdf");
  auto parsed_hardware_infos = hardware_interface::parse_control_resources_from_urdf(urdf_string);
  auto number_of_expected_hardware_components = 1;

  ASSERT_EQ(parsed_hardware_infos.size(), number_of_expected_hardware_components);

  auto standalone_mock_robot = std::make_shared<MockRobot>();
  franka_hardware::FrankaHardwareInterface standalone_interface{standalone_mock_robot, robot_type};
  auto return_type = standalone_interface.on_init(parsed_hardware_infos[0]);

  ASSERT_EQ(return_type,
            rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::ERROR);
}

TEST_F(FrankaHardwareInterfaceTest, givenFR3ComponentInfo_whenOnInitCalled_expectSuccess) {
  auto urdf_string = readFileToString(TEST_CASE_DIRECTORY + robot_type + ".urdf");
  auto parsed_hardware_infos = hardware_interface::parse_control_resources_from_urdf(urdf_string);
  auto number_of_expected_hardware_components = 1;

  ASSERT_EQ(parsed_hardware_infos.size(), number_of_expected_hardware_components);

  auto standalone_mock_robot = std::make_shared<MockRobot>();
  franka_hardware::FrankaHardwareInterface standalone_interface{standalone_mock_robot, robot_type};
  auto return_type = standalone_interface.on_init(parsed_hardware_infos[0]);

  ASSERT_EQ(return_type,
            rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS);
}

TEST_F(FrankaHardwareInterfaceTest, givenFR3CommandInterfaces_thenNumberIsSetupCorrectly) {
  const auto number_of_fr3_command_interfaces = 7 + 7 + 7  // for joint command interfaces
                                                + 6    // for cartesian velocity command interfaces
                                                + 2    // for elbow command interfaces
                                                + 16;  // for cartesian pose command interfaces

  ASSERT_EQ(exported_command_interfaces_.size(), number_of_fr3_command_interfaces);
}

TEST_F(FrankaHardwareInterfaceTest, givenThatTheRobotInterfacesSet_whenReadCalled_returnOk) {
  franka::RobotState robot_state;
  MockModel mock_model;
  MockModel* model_address = &mock_model;

  EXPECT_CALL(*default_mock_robot, readOnce()).WillOnce(testing::Return(robot_state));
  EXPECT_CALL(*default_mock_robot, getModel()).WillOnce(testing::Return(model_address));

  auto time = rclcpp::Time(0, 0);
  auto duration = rclcpp::Duration(0, 0);
  auto return_type = default_franka_hardware_interface.read(time, duration);
  ASSERT_EQ(return_type, hardware_interface::return_type::OK);
}

TEST_F(
    FrankaHardwareInterfaceTest,
    givenThatTheRobotInterfacesAreSet_whenCallExportState_returnZeroValuesAndCorrectInterfaceNames) {
  auto states = readAndExportStates();

  // Helper to find state interface by name
  auto findState = [&states](const std::string& name) {
    return std::find_if(states.begin(), states.end(),
                        [&name](const auto& s) { return s->get_name() == name; });
  };

  // Verify joint state interfaces exist with correct initial values
  for (size_t i = 1; i <= k_number_of_joints; i++) {
    const std::string joint_name = robot_type + "_" + k_joint_name + std::to_string(i);

    auto pos = findState(joint_name + "/" + k_position_controller);
    ASSERT_NE(pos, states.end()) << "Missing: " << joint_name << "/position";
    ASSERT_EQ((*pos)->get_optional().value_or(-1.0), 0.0);

    auto vel = findState(joint_name + "/" + k_velocity_controller);
    ASSERT_NE(vel, states.end()) << "Missing: " << joint_name << "/velocity";
    ASSERT_EQ((*vel)->get_optional().value_or(-1.0), 0.0);

    auto eff = findState(joint_name + "/" + k_effort_controller);
    ASSERT_NE(eff, states.end()) << "Missing: " << joint_name << "/effort";
    ASSERT_EQ((*eff)->get_optional().value_or(-1.0), 0.0);
  }

  // Verify special interfaces exist
  ASSERT_NE(findState(robot_type + "/robot_state"), states.end());
  ASSERT_NE(findState(robot_type + "/robot_model"), states.end());
  ASSERT_NE(findState(robot_type + "/robot_time"), states.end());

  // Verify F/T sensor interfaces exist
  const std::string sensor_name = robot_type + "_tcp";
  ASSERT_NE(findState(sensor_name + "/force.x"), states.end());
  ASSERT_NE(findState(sensor_name + "/force.y"), states.end());
  ASSERT_NE(findState(sensor_name + "/force.z"), states.end());
  ASSERT_NE(findState(sensor_name + "/torque.x"), states.end());
  ASSERT_NE(findState(sensor_name + "/torque.y"), states.end());
  ASSERT_NE(findState(sensor_name + "/torque.z"), states.end());

  // Verify total number of interfaces
  ASSERT_EQ(states.size(), kStateInterfaceSize);
}

namespace {
// The order interfaces are exported in changed with the migration off the deprecated raw-pointer
// Handle API (unlisted interfaces are now exported before joint interfaces, previously the other
// way round), so tests look interfaces up by name instead of a fixed index.
auto FindStateInterface(
    const std::vector<hardware_interface::StateInterface::ConstSharedPtr>& states,
    const std::string& name) -> hardware_interface::StateInterface::ConstSharedPtr {
  for (const auto& state : states) {
    if (state->get_name() == name) {
      return state;
    }
  }
  return nullptr;
}
}  // namespace

TEST_F(
    FrankaHardwareInterfaceTest,
    given_that_the_robot_interfaces_are_set_when_call_export_state_interface_robot_model_interface_exists) {
  auto states = readAndExportStates();
  MockModel* model_address = &mock_model_;

  const auto robot_model_state = FindStateInterface(states, "fr3/robot_model");
  ASSERT_NE(robot_model_state, nullptr);

  EXPECT_NEAR(robot_model_state->get_optional().value_or(0.0),
              *reinterpret_cast<double*>(&model_address),  // NOLINT
              k_EPS);  // testing that the casted mock_model ptr is correctly pushed to the state
                       // interface
}

TEST_F(
    FrankaHardwareInterfaceTest,
    given_that_the_robot_interfaces_are_set_when_call_export_state_interface_robot_state_interface_exists) {
  auto states = readAndExportStates();

  const auto robot_state_state = FindStateInterface(states, "fr3/robot_state");
  ASSERT_NE(robot_state_state, nullptr);

  // The state interface exports a pointer to the RealtimeThreadSafeBox.
  // Verify it is a valid (non-zero) pointer value.
  ASSERT_NE(robot_state_state->get_optional().value_or(0.0), 0.0);
}

TEST_F(FrankaHardwareInterfaceTest,
       givenFR3StateInterfaces_whenReadCalled_thenForceTorqueValuesMatchRobotState) {
  franka::RobotState robot_state;
  robot_state.K_F_ext_hat_K = {1.5, -2.3, 0.7, -0.1, 4.2, -3.8};

  auto states = readAndExportStates(robot_state);

  const std::string sensor_name = "fr3_tcp";
  const std::vector<std::string> interface_names = {
      sensor_name + "/force.x",  sensor_name + "/force.y",  sensor_name + "/force.z",
      sensor_name + "/torque.x", sensor_name + "/torque.y", sensor_name + "/torque.z"};

  for (size_t i = 0; i < interface_names.size(); i++) {
    auto it = std::find_if(states.begin(), states.end(), [&](const auto& state) {
      return state->get_name() == interface_names[i];
    });
    ASSERT_NE(it, states.end()) << "Missing: " << interface_names[i];
    EXPECT_NEAR((*it)->get_optional().value_or(0.0), robot_state.K_F_ext_hat_K[i], k_EPS)
        << "Value mismatch for " << interface_names[i];
  }
}

TEST_F(FrankaHardwareInterfaceTest,
       givenNoSensorInURDF_whenExportStateInterfaces_thenNoForceTorqueInterfacesRegistered) {
  // Simulate a hardware component without sensor declarations (e.g. mobile base)
  auto hardware_info_no_sensor = default_hardware_info;
  hardware_info_no_sensor.sensors.clear();

  auto mock_robot = std::make_shared<MockRobot>();
  auto driver = std::make_unique<franka_hardware::FrankaHardwareInterface>(mock_robot, robot_type);
  franka_hardware::FrankaHardwareInterface& hw_interface = *driver;

  hardware_interface::HardwareComponentParams params;
  params.hardware_info = hardware_info_no_sensor;
  params.clock = std::make_shared<rclcpp::Clock>();
  params.logger = rclcpp::get_logger("franka_hardware_interface_test_no_sensor");
  auto hw = std::make_unique<hardware_interface::System>(std::move(driver));
  ASSERT_EQ(hw->initialize(params).id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  auto states = hw->export_state_interfaces();

  franka::RobotState robot_state;
  MockModel mock_model;
  MockModel* model_address = &mock_model;
  EXPECT_CALL(*mock_robot, readOnce()).WillOnce(testing::Return(robot_state));
  EXPECT_CALL(*mock_robot, getModel()).WillOnce(testing::Return(model_address));

  auto time = rclcpp::Time(0);
  auto duration = rclcpp::Duration(0, 0);
  hw_interface.read(time, duration);

  ASSERT_EQ(states.size(), kStateInterfaceSizeWithoutSensor);

  // Verify no F/T interfaces exist
  for (const auto& state : states) {
    ASSERT_EQ(state->get_name().find("force."), std::string::npos)
        << "Unexpected F/T interface: " << state->get_name();
    ASSERT_EQ(state->get_name().find("torque."), std::string::npos)
        << "Unexpected F/T interface: " << state->get_name();
  }
}

TEST_P(FrankaHardwareInterfaceTest,
       when_prepare_command_mode_interface_for_stop_effort_interfaces_expect_ok) {
  std::string command_interface = GetParam();

  std::vector<std::string> stop_interface;

  for (size_t i = 0; i < default_hardware_info.joints.size(); i++) {
    const std::string joint_name = k_robot_type + "_" + k_joint_name + std::to_string(i + 1);
    stop_interface.push_back(joint_name + "/" + command_interface);
  }
  std::vector<std::string> start_interface = {};
  ASSERT_EQ(default_franka_hardware_interface.prepare_command_mode_switch(start_interface,
                                                                          stop_interface),
            hardware_interface::return_type::OK);
}

TEST_P(
    FrankaHardwareInterfaceTest,
    when_prepare_command_mode_interface_is_called_with_invalid_start_interface_number_expect_throw) {
  std::string command_interface = GetParam();

  std::vector<std::string> stop_interface;

  for (size_t i = 0; i < default_hardware_info.joints.size(); i++) {
    const std::string joint_name = k_robot_type + "_" + k_joint_name + std::to_string(i + 1);
    stop_interface.push_back(joint_name + "/" + command_interface);
  }
  std::vector<std::string> start_interface = {"fr3_joint1/effort"};
  EXPECT_THROW(default_franka_hardware_interface.prepare_command_mode_switch(start_interface,
                                                                             stop_interface),
               std::invalid_argument);
}

TEST_P(FrankaHardwareInterfaceTest,
       when_prepare_command_mode_interface_for_start_effort_interfaces_expect_ok) {
  std::string command_interface = GetParam();

  std::vector<std::string> start_interface;

  for (size_t i = 0; i < default_hardware_info.joints.size(); i++) {
    const std::string joint_name = k_robot_type + "_" + k_joint_name + std::to_string(i + 1);
    start_interface.push_back(joint_name + "/" + command_interface);
  }

  std::vector<std::string> stop_interface = {};

  ASSERT_EQ(default_franka_hardware_interface.prepare_command_mode_switch(start_interface,
                                                                          stop_interface),
            hardware_interface::return_type::OK);
}

TEST_P(
    FrankaHardwareInterfaceTest,
    when_prepare_command_mode_interface_is_called_with_invalid_stop_interface_number_expect_throw) {
  std::string command_interface = GetParam();

  std::vector<std::string> start_interface, stop_interface;

  for (size_t i = 0; i < default_hardware_info.joints.size(); i++) {
    const std::string joint_name = k_robot_type + "_" + k_joint_name + std::to_string(i + 1);
    stop_interface.push_back(joint_name + "/" + command_interface);
  }

  start_interface = {"fr3_joint1/effort"};

  EXPECT_THROW(default_franka_hardware_interface.prepare_command_mode_switch(start_interface,
                                                                             stop_interface),
               std::invalid_argument);
}

TEST_P(FrankaHardwareInterfaceTest, whenWriteCalled_expectOk) {
  std::string command_interface = GetParam();

  std::vector<std::string> start_interface;

  for (size_t i = 0; i < default_hardware_info.joints.size(); i++) {
    const std::string joint_name = k_robot_type + "_" + k_joint_name + std::to_string(i + 1);
    start_interface.push_back(joint_name + "/" + command_interface);
  }

  std::vector<std::string> stop_interface = {};

  ASSERT_EQ(default_franka_hardware_interface.prepare_command_mode_switch(start_interface,
                                                                          stop_interface),
            hardware_interface::return_type::OK);
  // can call write only after performing command mode switch
  ASSERT_EQ(default_franka_hardware_interface.perform_command_mode_switch(start_interface,
                                                                          stop_interface),
            hardware_interface::return_type::OK);

  const auto time = rclcpp::Time(0, 0);
  const auto duration = rclcpp::Duration(0, 0);

  // The switch marked the state stale: the first write() skips in every mode.
  EXPECT_CALL(*default_mock_robot, writeOnce(testing::_)).Times(0);
  ASSERT_EQ(default_franka_hardware_interface.write(time, duration),
            hardware_interface::return_type::OK);
  testing::Mock::VerifyAndClearExpectations(default_mock_robot.get());

  // A fresh read() clears the mark.
  EXPECT_CALL(*default_mock_robot, writeOnce(std::vector<double>{0, 0, 0, 0, 0, 0, 0}));
  ASSERT_EQ(default_franka_hardware_interface.read(time, duration),
            hardware_interface::return_type::OK);
  ASSERT_EQ(default_franka_hardware_interface.write(time, duration),
            hardware_interface::return_type::OK);
}

TEST_F(FrankaHardwareInterfaceTest, whenWriteCalledWithInifiteCommand_expectError) {
  franka::RobotState robot_state;
  robot_state.q = std::array<double, 7>{std::numeric_limits<double>::infinity()};

  EXPECT_CALL(*default_mock_robot, readOnce()).WillOnce(testing::Return(robot_state));
  EXPECT_CALL(*default_mock_robot, writeOnce(std::vector<double>{0, 0, 0, 0, 0, 0, 0})).Times(0);

  std::vector<std::string> start_interface;

  for (size_t i = 0; i < default_hardware_info.joints.size(); i++) {
    const std::string joint_name = k_robot_type + "_" + k_joint_name + std::to_string(i + 1);
    start_interface.push_back(joint_name + "/" + k_position_controller);
  }

  std::vector<std::string> stop_interface = {};

  ASSERT_EQ(default_franka_hardware_interface.prepare_command_mode_switch(start_interface,
                                                                          stop_interface),
            hardware_interface::return_type::OK);
  // can call write only after performing command mode switch
  ASSERT_EQ(default_franka_hardware_interface.perform_command_mode_switch(start_interface,
                                                                          stop_interface),
            hardware_interface::return_type::OK);

  const auto time = rclcpp::Time(0, 0);
  const auto duration = rclcpp::Duration(0, 0);

  ASSERT_EQ(default_franka_hardware_interface.read(time, duration),
            hardware_interface::return_type::OK);
  ASSERT_EQ(default_franka_hardware_interface.write(time, duration),
            hardware_interface::return_type::ERROR);
}

TEST_F(
    FrankaHardwareInterfaceTest,
    givenPositionJointCommandInterfaceInitialized_ifWriteCalledWithoutRead_expectWriteOnceNotToBeCalled) {
  EXPECT_CALL(*default_mock_robot, writeOnce(std::vector<double>{0, 0, 0, 0, 0, 0, 0})).Times(0);

  std::vector<std::string> start_interface;

  for (size_t i = 0; i < default_hardware_info.joints.size(); i++) {
    const std::string joint_name = k_robot_type + "_" + k_joint_name + std::to_string(i + 1);
    start_interface.push_back(joint_name + "/" + k_position_controller);
  }

  std::vector<std::string> stop_interface = {};

  ASSERT_EQ(default_franka_hardware_interface.prepare_command_mode_switch(start_interface,
                                                                          stop_interface),
            hardware_interface::return_type::OK);
  // can call write only after performing command mode switch
  ASSERT_EQ(default_franka_hardware_interface.perform_command_mode_switch(start_interface,
                                                                          stop_interface),
            hardware_interface::return_type::OK);

  const auto time = rclcpp::Time(0, 0);
  const auto duration = rclcpp::Duration(0, 0);

  ASSERT_EQ(default_franka_hardware_interface.write(time, duration),
            hardware_interface::return_type::OK);
}

TEST_F(FrankaHardwareInterfaceTest, when_on_activate_called_expect_success) {
  franka::RobotState robot_state;

  MockModel mock_model;
  MockModel* model_address = &mock_model;

  EXPECT_CALL(*default_mock_robot, readOnce()).WillOnce(testing::Return(robot_state));
  EXPECT_CALL(*default_mock_robot, getModel()).WillOnce(testing::Return(model_address));

  ASSERT_EQ(default_franka_hardware_interface.on_activate(rclcpp_lifecycle::State()),
            rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS);
}

TEST_F(FrankaHardwareInterfaceTest, when_on_deactivate_called_expect_success) {
  EXPECT_CALL(*default_mock_robot, stopRobot());

  ASSERT_EQ(default_franka_hardware_interface.on_deactivate(rclcpp_lifecycle::State()),
            rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS);
}

TEST_P(FrankaHardwareInterfaceTest,
       given_start_effort_interface_prepared_when_perform_command_mode_switch_called_expect_ok) {
  std::string command_interface = GetParam();

  if (command_interface == k_effort_controller) {
    EXPECT_CALL(*default_mock_robot, initializeTorqueInterface());
  } else if (command_interface == k_velocity_controller) {
    EXPECT_CALL(*default_mock_robot, initializeJointVelocityInterface());
  } else if (command_interface == k_position_controller) {
    EXPECT_CALL(*default_mock_robot, initializeJointPositionInterface());
  }

  std::vector<std::string> start_interface;

  for (size_t i = 0; i < default_hardware_info.joints.size(); i++) {
    const std::string joint_name = k_robot_type + "_" + k_joint_name + std::to_string(i + 1);
    start_interface.push_back(joint_name + "/" + command_interface);
  }

  std::vector<std::string> stop_interface = {};

  ASSERT_EQ(default_franka_hardware_interface.prepare_command_mode_switch(start_interface,
                                                                          stop_interface),
            hardware_interface::return_type::OK);

  ASSERT_EQ(default_franka_hardware_interface.perform_command_mode_switch(start_interface,
                                                                          stop_interface),
            hardware_interface::return_type::OK);
}

TEST_P(FrankaHardwareInterfaceTest,
       given_that_effort_control_started_perform_command_mode_switch_stop_expect_ok) {
  std::string command_interface = GetParam();

  EXPECT_CALL(*default_mock_robot, stopRobot()).Times(2);

  std::vector<std::string> start_interface;

  for (size_t i = 0; i < default_hardware_info.joints.size(); i++) {
    const std::string joint_name = k_robot_type + "_" + k_joint_name + std::to_string(i + 1);
    start_interface.push_back(joint_name + "/" + command_interface);
  }

  std::vector<std::string> stop_interface = {};

  ASSERT_EQ(default_franka_hardware_interface.prepare_command_mode_switch(start_interface,
                                                                          stop_interface),
            hardware_interface::return_type::OK);

  ASSERT_EQ(default_franka_hardware_interface.perform_command_mode_switch(start_interface,
                                                                          stop_interface),
            hardware_interface::return_type::OK);

  for (size_t i = 0; i < default_hardware_info.joints.size(); i++) {
    const std::string joint_name = k_robot_type + "_" + k_joint_name + std::to_string(i + 1);
    stop_interface.push_back(joint_name + "/" + command_interface);
  }

  start_interface.clear();

  ASSERT_EQ(default_franka_hardware_interface.prepare_command_mode_switch(start_interface,
                                                                          stop_interface),
            hardware_interface::return_type::OK);

  ASSERT_EQ(default_franka_hardware_interface.perform_command_mode_switch(start_interface,
                                                                          stop_interface),
            hardware_interface::return_type::OK);
}

TEST_F(
    FrankaHardwareInterfaceTest,
    given_param_service_server_setup_when_set_joint_stiffness_service_called_expect_robot_set_joint_stiffness_to_be_called) {
  auto expect_call_set_joint_stiffness = [&](std::shared_ptr<MockRobot> mock_robot) {
    EXPECT_CALL(*mock_robot, setJointStiffness(testing::_)).Times(1);
  };
  franka_msgs::srv::SetJointStiffness::Response response;
  get_param_service_response<franka_msgs::srv::SetJointStiffness,
                             franka_msgs::srv::SetJointStiffness::Request,
                             franka_msgs::srv::SetJointStiffness::Response>(
      expect_call_set_joint_stiffness, "service_server/set_joint_stiffness", response);

  ASSERT_TRUE(response.success) << "service error: " << response.error;
}

TEST_F(
    FrankaHardwareInterfaceTest,
    given_param_service_server_setup_when_set_joint_cartesian_service_called_expect_robot_set_joint_cartesian_to_be_called) {
  auto expect_call_set_cartesian_stiffness = [&](std::shared_ptr<MockRobot> mock_robot) {
    EXPECT_CALL(*mock_robot, setCartesianStiffness(testing::_)).Times(1);
  };
  franka_msgs::srv::SetCartesianStiffness::Response response;
  get_param_service_response<franka_msgs::srv::SetCartesianStiffness,
                             franka_msgs::srv::SetCartesianStiffness::Request,
                             franka_msgs::srv::SetCartesianStiffness::Response>(
      expect_call_set_cartesian_stiffness, "service_server/set_cartesian_stiffness", response);

  ASSERT_TRUE(response.success) << "service error: " << response.error;
}

TEST_F(
    FrankaHardwareInterfaceTest,
    given_param_service_server_setup_when_set_load_service_called_expect_robot_set_load_to_be_called) {
  auto expect_call_set_load = [&](std::shared_ptr<MockRobot> mock_robot) {
    EXPECT_CALL(*mock_robot, setLoad(testing::_)).Times(1);
  };
  franka_msgs::srv::SetLoad::Response response;
  get_param_service_response<franka_msgs::srv::SetLoad, franka_msgs::srv::SetLoad::Request,
                             franka_msgs::srv::SetLoad::Response>(
      expect_call_set_load, "service_server/set_load", response);

  ASSERT_TRUE(response.success) << "service error: " << response.error;
}

TEST_F(
    FrankaHardwareInterfaceTest,
    given_param_service_server_setup_when_set_tcp_frame_service_called_expect_robot_set_tcp_frame_to_be_called) {
  auto expect_call_set_tcp_frame = [&](std::shared_ptr<MockRobot> mock_robot) {
    EXPECT_CALL(*mock_robot, setTCPFrame(testing::_)).Times(1);
  };
  franka_msgs::srv::SetTCPFrame::Response response;
  get_param_service_response<franka_msgs::srv::SetTCPFrame, franka_msgs::srv::SetTCPFrame::Request,
                             franka_msgs::srv::SetTCPFrame::Response>(
      expect_call_set_tcp_frame, "service_server/set_tcp_frame", response);

  ASSERT_TRUE(response.success) << "service error: " << response.error;
}

TEST_F(
    FrankaHardwareInterfaceTest,
    given_param_service_server_setup_when_set_stiffness_frame_service_called_expect_robot_set_stiffness_frame_to_be_called) {
  auto expect_call_set_stiffness_frame = [&](std::shared_ptr<MockRobot> mock_robot) {
    EXPECT_CALL(*mock_robot, setStiffnessFrame(testing::_)).Times(1);
  };
  franka_msgs::srv::SetStiffnessFrame::Response response;
  get_param_service_response<franka_msgs::srv::SetStiffnessFrame,
                             franka_msgs::srv::SetStiffnessFrame::Request,
                             franka_msgs::srv::SetStiffnessFrame::Response>(
      expect_call_set_stiffness_frame, "service_server/set_stiffness_frame", response);

  ASSERT_TRUE(response.success) << "service error: " << response.error;
}

TEST_F(
    FrankaHardwareInterfaceTest,
    given_param_service_server_setup_when_set_force_torque_collision_behavior_service_called_expect_same_function_in_robot_class_to_be_called) {
  auto expect_call_set_force_torque_collision_behavior =
      [&](std::shared_ptr<MockRobot> mock_robot) {
        EXPECT_CALL(*mock_robot, setForceTorqueCollisionBehavior(testing::_)).Times(1);
      };
  franka_msgs::srv::SetForceTorqueCollisionBehavior::Response response;
  get_param_service_response<franka_msgs::srv::SetForceTorqueCollisionBehavior,
                             franka_msgs::srv::SetForceTorqueCollisionBehavior::Request,
                             franka_msgs::srv::SetForceTorqueCollisionBehavior::Response>(
      expect_call_set_force_torque_collision_behavior,
      "service_server/set_force_torque_collision_behavior", response);

  ASSERT_TRUE(response.success) << "service error: " << response.error;
}

TEST_F(
    FrankaHardwareInterfaceTest,
    given_param_service_server_setup_when_set_full_collision_behavior_service_called_expect_same_function_in_robot_class_to_be_called) {
  auto expect_call_set_full_collision_behavior = [&](std::shared_ptr<MockRobot> mock_robot) {
    EXPECT_CALL(*mock_robot, setFullCollisionBehavior(testing::_)).Times(1);
  };
  franka_msgs::srv::SetFullCollisionBehavior::Response response;
  get_param_service_response<franka_msgs::srv::SetFullCollisionBehavior,
                             franka_msgs::srv::SetFullCollisionBehavior::Request,
                             franka_msgs::srv::SetFullCollisionBehavior::Response>(
      expect_call_set_full_collision_behavior, "service_server/set_full_collision_behavior",
      response);

  ASSERT_TRUE(response.success) << "service error: " << response.error;
}

TEST_F(FrankaHardwareInterfaceTest, set_joint_stiffness_throws_error) {
  auto set_joint_stiffness_mock_throw = [&](std::shared_ptr<MockRobot> mock_robot) {
    EXPECT_CALL(*mock_robot, setJointStiffness(testing::_))
        .Times(1)
        .WillRepeatedly(testing::Throw((franka::NetworkException("network error"))));
  };
  franka_msgs::srv::SetJointStiffness::Response response;
  get_param_service_response<franka_msgs::srv::SetJointStiffness,
                             franka_msgs::srv::SetJointStiffness::Request,
                             franka_msgs::srv::SetJointStiffness::Response>(
      set_joint_stiffness_mock_throw, "service_server/set_joint_stiffness", response);

  ASSERT_FALSE(response.success);
}

TEST_F(FrankaHardwareInterfaceTest, set_cartesian_stiffness_throws_error) {
  auto set_cartesian_stiffness_mock_throw = [&](std::shared_ptr<MockRobot> mock_robot) {
    EXPECT_CALL(*mock_robot, setCartesianStiffness(testing::_))
        .Times(1)
        .WillRepeatedly(testing::Throw(franka::NetworkException("network error")));
  };
  franka_msgs::srv::SetCartesianStiffness::Response response;
  get_param_service_response<franka_msgs::srv::SetCartesianStiffness,
                             franka_msgs::srv::SetCartesianStiffness::Request,
                             franka_msgs::srv::SetCartesianStiffness::Response>(
      set_cartesian_stiffness_mock_throw, "service_server/set_cartesian_stiffness", response);
  ASSERT_FALSE(response.success);
  ASSERT_FALSE(response.error.empty());
}

TEST_F(FrankaHardwareInterfaceTest, set_load_throws_error) {
  auto set_load_mock_throw = [&](std::shared_ptr<MockRobot> mock_robot) {
    EXPECT_CALL(*mock_robot, setLoad(testing::_))
        .Times(1)
        .WillRepeatedly(testing::Throw(franka::NetworkException("network error")));
  };
  franka_msgs::srv::SetLoad::Response response;
  get_param_service_response<franka_msgs::srv::SetLoad, franka_msgs::srv::SetLoad::Request,
                             franka_msgs::srv::SetLoad::Response>(
      set_load_mock_throw, "service_server/set_load", response);

  ASSERT_FALSE(response.success);
  ASSERT_FALSE(response.error.empty());
}

TEST_F(FrankaHardwareInterfaceTest, set_EE_frame_throws_error) {
  auto set_tcp_frame_mock_throw = [&](std::shared_ptr<MockRobot> mock_robot) {
    EXPECT_CALL(*mock_robot, setTCPFrame(testing::_))
        .Times(1)
        .WillRepeatedly(testing::Throw(franka::NetworkException("network error")));
  };
  franka_msgs::srv::SetTCPFrame::Response response;
  get_param_service_response<franka_msgs::srv::SetTCPFrame, franka_msgs::srv::SetTCPFrame::Request,
                             franka_msgs::srv::SetTCPFrame::Response>(
      set_tcp_frame_mock_throw, "service_server/set_tcp_frame", response);
  ASSERT_FALSE(response.success);
  ASSERT_FALSE(response.error.empty());
}

TEST_F(FrankaHardwareInterfaceTest, set_K_frame_throws_error) {
  auto set_stiffness_frame_mock_throw = [&](std::shared_ptr<MockRobot> mock_robot) {
    EXPECT_CALL(*mock_robot, setStiffnessFrame(testing::_))
        .Times(1)
        .WillRepeatedly(testing::Throw(franka::NetworkException("network error")));
  };
  franka_msgs::srv::SetStiffnessFrame::Response response;
  get_param_service_response<franka_msgs::srv::SetStiffnessFrame,
                             franka_msgs::srv::SetStiffnessFrame::Request,
                             franka_msgs::srv::SetStiffnessFrame::Response>(
      set_stiffness_frame_mock_throw, "service_server/set_stiffness_frame", response);
  ASSERT_FALSE(response.success);
  ASSERT_FALSE(response.error.empty());
}

TEST_F(FrankaHardwareInterfaceTest, set_force_torque_collision_behavior_throws_error) {
  auto set_force_torque_collision_behavior_mock_throw = [&](std::shared_ptr<MockRobot> mock_robot) {
    EXPECT_CALL(*mock_robot, setForceTorqueCollisionBehavior(testing::_))
        .Times(1)
        .WillRepeatedly(testing::Throw(franka::NetworkException("network error")));
  };

  franka_msgs::srv::SetForceTorqueCollisionBehavior::Response response;
  get_param_service_response<franka_msgs::srv::SetForceTorqueCollisionBehavior,
                             franka_msgs::srv::SetForceTorqueCollisionBehavior::Request,
                             franka_msgs::srv::SetForceTorqueCollisionBehavior::Response>(
      set_force_torque_collision_behavior_mock_throw,
      "service_server/set_force_torque_collision_behavior", response);
  ASSERT_FALSE(response.success);
  ASSERT_FALSE(response.error.empty());
}

TEST_F(FrankaHardwareInterfaceTest, set_full_collision_behavior_throws_error) {
  auto set_full_collision_behavior_mock_throw = [&](std::shared_ptr<MockRobot> mock_robot) {
    EXPECT_CALL(*mock_robot, setFullCollisionBehavior(testing::_))
        .Times(1)
        .WillRepeatedly(testing::Throw(franka::NetworkException("network error")));
  };
  franka_msgs::srv::SetFullCollisionBehavior::Response response;
  get_param_service_response<franka_msgs::srv::SetFullCollisionBehavior,
                             franka_msgs::srv::SetFullCollisionBehavior::Request,
                             franka_msgs::srv::SetFullCollisionBehavior::Response>(
      set_full_collision_behavior_mock_throw, "service_server/set_full_collision_behavior",
      response);
  ASSERT_FALSE(response.success);
  ASSERT_FALSE(response.error.empty());
}

TEST_F(FrankaHardwareInterfaceTest,
       set_load_throws_invalid_operation_exception_returns_error_not_crash) {
  // Regression test: before the fix, throwing InvalidOperationException (e.g. calling
  // setLoad during an active move) would escape uncaught and crash the process.
  auto set_load_mock_throw = [&](std::shared_ptr<MockRobot> mock_robot) {
    EXPECT_CALL(*mock_robot, setLoad(testing::_))
        .Times(1)
        .WillRepeatedly(
            testing::Throw(franka::InvalidOperationException("setLoad not possible during move")));
  };
  franka_msgs::srv::SetLoad::Response response;
  get_param_service_response<franka_msgs::srv::SetLoad, franka_msgs::srv::SetLoad::Request,
                             franka_msgs::srv::SetLoad::Response>(
      set_load_mock_throw, "service_server/set_load", response);

  ASSERT_FALSE(response.success);
  ASSERT_FALSE(response.error.empty());
}

TEST_F(FrankaHardwareInterfaceTest,
       set_joint_stiffness_throws_control_exception_returns_error_not_crash) {
  auto mock_throw = [&](std::shared_ptr<MockRobot> mock_robot) {
    EXPECT_CALL(*mock_robot, setJointStiffness(testing::_))
        .Times(1)
        .WillRepeatedly(testing::Throw(franka::ControlException("reflex during param set")));
  };
  franka_msgs::srv::SetJointStiffness::Response response;
  get_param_service_response<franka_msgs::srv::SetJointStiffness,
                             franka_msgs::srv::SetJointStiffness::Request,
                             franka_msgs::srv::SetJointStiffness::Response>(
      mock_throw, "service_server/set_joint_stiffness", response);

  ASSERT_FALSE(response.success);
  ASSERT_FALSE(response.error.empty());
}

// Tests for eager claiming bug fix - these would fail before the fix
TEST_F(FrankaHardwareInterfaceTest,
       when_prepare_command_mode_with_mixed_hardware_interfaces_only_claims_own_interfaces) {
  // This test demonstrates the fix for the eager claiming bug
  // Previously, Franka would claim ANY interface ending with "position"
  // Now it only claims interfaces that it actually exports
  std::vector<std::string> mixed_interfaces = {
      // Franka interfaces (should be claimed)
      robot_type + "_joint1/position", robot_type + "_joint2/position",
      robot_type + "_joint3/position", robot_type + "_joint4/position",
      robot_type + "_joint5/position", robot_type + "_joint6/position",
      robot_type + "_joint7/position",

      // Gripper interfaces (should NOT be claimed by Franka)
      "gripper_finger1/position", "gripper_finger2/position",

      // External sensor interfaces (should NOT be claimed by Franka)
      "force_sensor/force", "external_joint/position"};

  std::vector<std::string> empty_interfaces = {};

  ASSERT_EQ(default_franka_hardware_interface.prepare_command_mode_switch(mixed_interfaces,
                                                                          empty_interfaces),
            hardware_interface::return_type::OK);
}

TEST_F(FrankaHardwareInterfaceTest,
       when_prepare_command_mode_with_foreign_interfaces_expect_ignore) {
  // Test that Franka completely ignores interfaces from other hardware
  std::vector<std::string> only_gripper_interfaces = {
      "gripper_finger1/position", "gripper_finger2/position", "gripper_finger1/velocity",
      "gripper_finger2/velocity"};

  std::vector<std::string> empty_interfaces = {};

  ASSERT_EQ(default_franka_hardware_interface.prepare_command_mode_switch(only_gripper_interfaces,
                                                                          empty_interfaces),
            hardware_interface::return_type::OK);
}

TEST_F(FrankaHardwareInterfaceTest,
       givenControlExceptionDuringRead_whenWriteCalled_thenDeactivateWithoutStoppingRobot) {
  MockModel mock_model;
  MockModel* model_address = &mock_model;

  EXPECT_CALL(*default_mock_robot, getModel()).WillOnce(testing::Return(model_address));
  EXPECT_CALL(*default_mock_robot, readOnce())
      .WillOnce(testing::Throw(franka::ControlException("test reflex error")));
  EXPECT_CALL(*default_mock_robot, stopRobot()).Times(0);

  auto time = rclcpp::Time(0, 0);
  auto duration = rclcpp::Duration(0, 0);
  // read() catches ControlException, latches, returns OK so the write cycle can request DEACTIVATE.
  ASSERT_EQ(default_franka_hardware_interface.read(time, duration),
            hardware_interface::return_type::OK);
  ASSERT_EQ(default_franka_hardware_interface.write(time, duration),
            hardware_interface::return_type::DEACTIVATE);
  // Still latched: write keeps requesting DEACTIVATE and must not call stopRobot.
  ASSERT_EQ(default_franka_hardware_interface.write(time, duration),
            hardware_interface::return_type::DEACTIVATE);
}

TEST_F(FrankaHardwareInterfaceTest,
       givenControlFaultLatched_whenReadCalledAgain_thenRobotStateIsNotRefreshed) {
  MockModel mock_model;
  MockModel* model_address = &mock_model;

  franka::RobotState pre_fault_state;
  pre_fault_state.q = {0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7};
  pre_fault_state.dq = {1.1, 1.2, 1.3, 1.4, 1.5, 1.6, 1.7};
  pre_fault_state.tau_J = {2.1, 2.2, 2.3, 2.4, 2.5, 2.6, 2.7};

  EXPECT_CALL(*default_mock_robot, getModel()).WillOnce(testing::Return(model_address));
  // One successful read, one ControlException that latches. Further read() calls must not
  // invoke readOnce — gmock fails on unexpected calls after this sequence is exhausted.
  EXPECT_CALL(*default_mock_robot, readOnce())
      .WillOnce(testing::Return(pre_fault_state))
      .WillOnce(testing::Throw(franka::ControlException("test control fault")));

  auto time = rclcpp::Time(0, 0);
  auto duration = rclcpp::Duration(0, 0);

  ASSERT_EQ(default_franka_hardware_interface.read(time, duration),
            hardware_interface::return_type::OK);

  auto& states = exported_state_interfaces_;
  assertExportedJointStatesMatch(states, robot_type, pre_fault_state);

  // ControlException latches the fault and returns OK without refreshing exported state.
  ASSERT_EQ(default_franka_hardware_interface.read(time, duration),
            hardware_interface::return_type::OK);
  assertExportedJointStatesMatch(states, robot_type, pre_fault_state);

  // While latched, read() keeps returning OK and must leave exported state untouched.
  ASSERT_EQ(default_franka_hardware_interface.read(time, duration),
            hardware_interface::return_type::OK);
  assertExportedJointStatesMatch(states, robot_type, pre_fault_state);
}

TEST_F(FrankaHardwareInterfaceTest,
       givenNetworkExceptionDuringRead_whenReadCalled_thenReturnsError) {
  MockModel mock_model;
  MockModel* model_address = &mock_model;

  EXPECT_CALL(*default_mock_robot, getModel()).WillOnce(testing::Return(model_address));
  EXPECT_CALL(*default_mock_robot, readOnce())
      .Times(1)
      .WillOnce(testing::Throw(franka::NetworkException("connection lost")));

  auto time = rclcpp::Time(0, 0);
  auto duration = rclcpp::Duration(0, 0);
  // NetworkException is not a control-fault latch — read must surface ERROR.
  ASSERT_EQ(default_franka_hardware_interface.read(time, duration),
            hardware_interface::return_type::ERROR);
}

TEST_F(FrankaHardwareInterfaceTest,
       givenNetworkExceptionDuringWrite_whenWriteCalled_thenReturnsError) {
  franka::RobotState robot_state;
  robot_state.q = std::array<double, 7>{0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7};
  robot_state.dq = std::array<double, 7>{1.1, 1.2, 1.3, 1.4, 1.5, 1.6, 1.7};
  robot_state.tau_J = std::array<double, 7>{2.1, 2.2, 2.3, 2.4, 2.5, 2.6, 2.7};
  MockModel mock_model;
  MockModel* model_address = &mock_model;
  auto expected_positions = std::vector<double>{robot_state.q.begin(), robot_state.q.end()};

  EXPECT_CALL(*default_mock_robot, stopRobot()).Times(testing::AnyNumber());
  EXPECT_CALL(*default_mock_robot, getModel()).WillRepeatedly(testing::Return(model_address));
  EXPECT_CALL(*default_mock_robot, readOnce()).WillRepeatedly(testing::Return(robot_state));
  EXPECT_CALL(*default_mock_robot, initializeJointPositionInterface());

  ASSERT_EQ(default_franka_hardware_interface.on_activate(rclcpp_lifecycle::State()),
            CallbackReturn::SUCCESS);

  std::vector<std::string> start_interface;
  for (size_t i = 0; i < default_hardware_info.joints.size(); i++) {
    start_interface.push_back(k_robot_type + "_" + k_joint_name + std::to_string(i + 1) + "/" +
                              k_position_controller);
  }
  std::vector<std::string> stop_interface = {};
  default_franka_hardware_interface.prepare_command_mode_switch(start_interface, stop_interface);
  default_franka_hardware_interface.perform_command_mode_switch(start_interface, stop_interface);
  testing::Mock::VerifyAndClearExpectations(default_mock_robot.get());

  // NetworkException must not be absorbed by the mode-switch runtime_error path.
  EXPECT_CALL(*default_mock_robot, getModel()).WillRepeatedly(testing::Return(model_address));
  EXPECT_CALL(*default_mock_robot, readOnce()).WillRepeatedly(testing::Return(robot_state));
  EXPECT_CALL(*default_mock_robot, stopRobot()).Times(0);
  EXPECT_CALL(*default_mock_robot, writeOnce(expected_positions))
      .Times(1)
      .WillOnce(testing::Throw(franka::NetworkException("connection lost")));

  auto time = rclcpp::Time(0, 0);
  auto duration = rclcpp::Duration(0, 0);
  ASSERT_EQ(default_franka_hardware_interface.read(time, duration),
            hardware_interface::return_type::OK);
  ASSERT_EQ(default_franka_hardware_interface.write(time, duration),
            hardware_interface::return_type::ERROR);
}

TEST_F(FrankaHardwareInterfaceTest,
       givenControlExceptionDuringWrite_whenWriteCalled_thenLatchesAndReturnsDeactivate) {
  franka::RobotState robot_state;
  robot_state.q = std::array<double, 7>{0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7};
  robot_state.dq = std::array<double, 7>{1.1, 1.2, 1.3, 1.4, 1.5, 1.6, 1.7};
  robot_state.tau_J = std::array<double, 7>{2.1, 2.2, 2.3, 2.4, 2.5, 2.6, 2.7};
  MockModel mock_model;
  MockModel* model_address = &mock_model;
  auto expected_positions = std::vector<double>{robot_state.q.begin(), robot_state.q.end()};

  EXPECT_CALL(*default_mock_robot, stopRobot()).Times(testing::AnyNumber());
  EXPECT_CALL(*default_mock_robot, getModel()).WillRepeatedly(testing::Return(model_address));
  EXPECT_CALL(*default_mock_robot, readOnce()).WillRepeatedly(testing::Return(robot_state));
  EXPECT_CALL(*default_mock_robot, initializeJointPositionInterface());

  ASSERT_EQ(default_franka_hardware_interface.on_activate(rclcpp_lifecycle::State()),
            CallbackReturn::SUCCESS);

  std::vector<std::string> start_interface;
  for (size_t i = 0; i < default_hardware_info.joints.size(); i++) {
    start_interface.push_back(k_robot_type + "_" + k_joint_name + std::to_string(i + 1) + "/" +
                              k_position_controller);
  }
  std::vector<std::string> stop_interface = {};
  default_franka_hardware_interface.prepare_command_mode_switch(start_interface, stop_interface);
  default_franka_hardware_interface.perform_command_mode_switch(start_interface, stop_interface);
  testing::Mock::VerifyAndClearExpectations(default_mock_robot.get());

  // After mode switch, ControlException on write must DEACTIVATE without stopRobot.
  EXPECT_CALL(*default_mock_robot, getModel()).WillRepeatedly(testing::Return(model_address));
  EXPECT_CALL(*default_mock_robot, readOnce()).WillRepeatedly(testing::Return(robot_state));
  EXPECT_CALL(*default_mock_robot, stopRobot()).Times(0);
  EXPECT_CALL(*default_mock_robot, writeOnce(expected_positions))
      .Times(1)
      .WillOnce(testing::Throw(franka::ControlException("test write reflex")));

  auto time = rclcpp::Time(0, 0);
  auto duration = rclcpp::Duration(0, 0);
  ASSERT_EQ(default_franka_hardware_interface.read(time, duration),
            hardware_interface::return_type::OK);

  auto& states = exported_state_interfaces_;
  assertExportedJointStatesMatch(states, robot_type, robot_state);

  ASSERT_EQ(default_franka_hardware_interface.write(time, duration),
            hardware_interface::return_type::DEACTIVATE);
  // Write-path ControlException latches: exported state stays at last successful read, and a
  // second write must DEACTIVATE without calling writeOnce again (enforced by Times(1)).
  assertExportedJointStatesMatch(states, robot_type, robot_state);
  ASSERT_EQ(default_franka_hardware_interface.write(time, duration),
            hardware_interface::return_type::DEACTIVATE);
  assertExportedJointStatesMatch(states, robot_type, robot_state);
}

TEST_F(FrankaHardwareInterfaceTest,
       givenControlExceptionDuringActivationRead_whenOnActivateCalled_thenActivationFails) {
  MockModel mock_model;
  MockModel* model_address = &mock_model;

  EXPECT_CALL(*default_mock_robot, getModel()).WillRepeatedly(testing::Return(model_address));
  EXPECT_CALL(*default_mock_robot, readOnce())
      .WillOnce(testing::Throw(franka::ControlException("test activation reflex")));
  EXPECT_CALL(*default_mock_robot, stopRobot()).Times(0);

  // read() returns OK after latching; activation must still fail before buffer inspect.
  ASSERT_EQ(default_franka_hardware_interface.on_activate(rclcpp_lifecycle::State()),
            CallbackReturn::FAILURE);
}

TEST_F(FrankaHardwareInterfaceTest,
       givenReflexRobotStateDuringActivation_whenOnActivateCalled_thenActivationFails) {
  MockModel mock_model;
  MockModel* model_address = &mock_model;
  franka::RobotState reflex_state;
  reflex_state.robot_mode = franka::RobotMode::kReflex;
  franka::RobotState recovered_state;

  auto time = rclcpp::Time(0, 0);
  auto duration = rclcpp::Duration(0, 0);

  // Operational ControlException → read OK + write DEACTIVATE; on_deactivate clears the latch.
  EXPECT_CALL(*default_mock_robot, getModel()).WillRepeatedly(testing::Return(model_address));
  EXPECT_CALL(*default_mock_robot, readOnce())
      .WillOnce(testing::Throw(franka::ControlException("test reflex error")));
  EXPECT_CALL(*default_mock_robot, stopRobot()).Times(1);

  ASSERT_EQ(default_franka_hardware_interface.read(time, duration),
            hardware_interface::return_type::OK);
  ASSERT_EQ(default_franka_hardware_interface.write(time, duration),
            hardware_interface::return_type::DEACTIVATE);
  ASSERT_EQ(default_franka_hardware_interface.on_deactivate(rclcpp_lifecycle::State()),
            CallbackReturn::SUCCESS);
  testing::Mock::VerifyAndClearExpectations(default_mock_robot.get());

  // After deactivate, real HW returns a RobotState with kReflex (not another ControlException).
  // State-based activation FAILURE must not call stopRobot.
  EXPECT_CALL(*default_mock_robot, getModel()).WillRepeatedly(testing::Return(model_address));
  EXPECT_CALL(*default_mock_robot, readOnce())
      .WillOnce(testing::Return(reflex_state))
      .WillOnce(testing::Return(recovered_state));
  EXPECT_CALL(*default_mock_robot, stopRobot()).Times(0);

  ASSERT_EQ(default_franka_hardware_interface.on_activate(rclcpp_lifecycle::State()),
            CallbackReturn::FAILURE);

  // Retry after the robot reports a recovered state succeeds and clears the control-fault latch.
  ASSERT_EQ(default_franka_hardware_interface.on_activate(rclcpp_lifecycle::State()),
            CallbackReturn::SUCCESS);
  ASSERT_EQ(default_franka_hardware_interface.write(time, duration),
            hardware_interface::return_type::OK);
}

TEST_F(
    FrankaHardwareInterfaceTest,
    givenCurrentErrorsDuringActivation_whenOnActivateCalled_thenActivationFailsWithoutStopRobot) {
  MockModel mock_model;
  MockModel* model_address = &mock_model;
  const franka::RobotState error_state = makeRobotStateWithJointReflexError();

  EXPECT_CALL(*default_mock_robot, getModel()).WillRepeatedly(testing::Return(model_address));
  EXPECT_CALL(*default_mock_robot, readOnce()).WillOnce(testing::Return(error_state));
  EXPECT_CALL(*default_mock_robot, stopRobot()).Times(0);

  ASSERT_EQ(default_franka_hardware_interface.on_activate(rclcpp_lifecycle::State()),
            CallbackReturn::FAILURE);
}

TEST_F(FrankaHardwareInterfaceTest, whenOnActivateCalled_expectRunningFlagsReset) {
  franka::RobotState robot_state;
  MockModel mock_model;
  MockModel* model_address = &mock_model;

  // First, start a position interface so running flag is set
  EXPECT_CALL(*default_mock_robot, stopRobot()).Times(testing::AnyNumber());
  EXPECT_CALL(*default_mock_robot, initializeJointPositionInterface());
  EXPECT_CALL(*default_mock_robot, readOnce()).WillRepeatedly(testing::Return(robot_state));
  EXPECT_CALL(*default_mock_robot, getModel()).WillRepeatedly(testing::Return(model_address));

  std::vector<std::string> start_interface;
  for (size_t i = 0; i < default_hardware_info.joints.size(); i++) {
    start_interface.push_back(k_robot_type + "_" + k_joint_name + std::to_string(i + 1) + "/" +
                              k_position_controller);
  }
  std::vector<std::string> stop_interface = {};

  default_franka_hardware_interface.prepare_command_mode_switch(start_interface, stop_interface);
  default_franka_hardware_interface.perform_command_mode_switch(start_interface, stop_interface);

  // Now call on_activate — running flags should be reset
  ASSERT_EQ(default_franka_hardware_interface.on_activate(rclcpp_lifecycle::State()),
            CallbackReturn::SUCCESS);

  // After on_activate, perform_command_mode_switch should re-initialize because
  // running flag was reset (initializeJointPositionInterface called again)
  EXPECT_CALL(*default_mock_robot, initializeJointPositionInterface());
  default_franka_hardware_interface.prepare_command_mode_switch(start_interface, stop_interface);
  ASSERT_EQ(default_franka_hardware_interface.perform_command_mode_switch(start_interface,
                                                                          stop_interface),
            hardware_interface::return_type::OK);
}

TEST_F(FrankaHardwareInterfaceTest,
       givenPositionInterfaceActiveAndUsed_whenOnActivateCalledAgain_expectWriteBlocksUntilRead) {
  franka::RobotState robot_state;
  robot_state.q = std::array<double, 7>{0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7};
  MockModel mock_model;
  MockModel* model_address = &mock_model;

  auto expected_positions = std::vector<double>{robot_state.q.begin(), robot_state.q.end()};

  EXPECT_CALL(*default_mock_robot, stopRobot()).Times(testing::AnyNumber());
  EXPECT_CALL(*default_mock_robot, readOnce()).WillRepeatedly(testing::Return(robot_state));
  EXPECT_CALL(*default_mock_robot, getModel()).WillRepeatedly(testing::Return(model_address));
  EXPECT_CALL(*default_mock_robot, initializeJointPositionInterface()).Times(2);
  EXPECT_CALL(*default_mock_robot, writeOnce(expected_positions)).Times(testing::AnyNumber());

  std::vector<std::string> start_interface;
  for (size_t i = 0; i < default_hardware_info.joints.size(); i++) {
    start_interface.push_back(k_robot_type + "_" + k_joint_name + std::to_string(i + 1) + "/" +
                              k_position_controller);
  }
  std::vector<std::string> stop_interface = {};

  const auto time = rclcpp::Time(0, 0);
  const auto duration = rclcpp::Duration(0, 0);

  // Phase 1: normal activation cycle — read clears first_update, write sends command
  default_franka_hardware_interface.prepare_command_mode_switch(start_interface, stop_interface);
  default_franka_hardware_interface.perform_command_mode_switch(start_interface, stop_interface);
  default_franka_hardware_interface.read(time, duration);
  default_franka_hardware_interface.write(time, duration);

  // Phase 2: re-activate (simulates error recovery)
  default_franka_hardware_interface.on_activate(rclcpp_lifecycle::State());

  // Re-claim the position interface
  default_franka_hardware_interface.prepare_command_mode_switch(start_interface, stop_interface);
  default_franka_hardware_interface.perform_command_mode_switch(start_interface, stop_interface);

  // Write before read should NOT call writeOnce (first_update must guard it)
  EXPECT_CALL(*default_mock_robot, writeOnce(expected_positions)).Times(0);
  ASSERT_EQ(default_franka_hardware_interface.write(time, duration),
            hardware_interface::return_type::OK);
  testing::Mock::VerifyAndClearExpectations(default_mock_robot.get());

  // After read, write should call writeOnce with current joint positions
  EXPECT_CALL(*default_mock_robot, readOnce()).WillOnce(testing::Return(robot_state));
  EXPECT_CALL(*default_mock_robot, writeOnce(expected_positions)).Times(1);
  default_franka_hardware_interface.read(time, duration);
  ASSERT_EQ(default_franka_hardware_interface.write(time, duration),
            hardware_interface::return_type::OK);
}

TEST_F(FrankaHardwareInterfaceTest,
       givenOnActivateCalled_whenPositionModeStarted_expectWriteBlocksUntilReadProvidesState) {
  franka::RobotState robot_state;
  robot_state.q = std::array<double, 7>{0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7};
  MockModel mock_model;
  MockModel* model_address = &mock_model;

  EXPECT_CALL(*default_mock_robot, stopRobot()).Times(testing::AnyNumber());
  EXPECT_CALL(*default_mock_robot, readOnce()).WillRepeatedly(testing::Return(robot_state));
  EXPECT_CALL(*default_mock_robot, getModel()).WillRepeatedly(testing::Return(model_address));
  EXPECT_CALL(*default_mock_robot, initializeJointPositionInterface());

  // on_activate internally calls read() — this must NOT clear needs_initial_command_
  ASSERT_EQ(default_franka_hardware_interface.on_activate(rclcpp_lifecycle::State()),
            CallbackReturn::SUCCESS);

  std::vector<std::string> start_interface;
  for (size_t i = 0; i < default_hardware_info.joints.size(); i++) {
    start_interface.push_back(k_robot_type + "_" + k_joint_name + std::to_string(i + 1) + "/" +
                              k_position_controller);
  }
  std::vector<std::string> stop_interface = {};

  default_franka_hardware_interface.prepare_command_mode_switch(start_interface, stop_interface);
  default_franka_hardware_interface.perform_command_mode_switch(start_interface, stop_interface);

  const auto time = rclcpp::Time(0, 0);
  const auto duration = rclcpp::Duration(0, 0);

  // Write immediately after mode switch without read — must NOT send stale commands
  EXPECT_CALL(*default_mock_robot,
              writeOnce(std::vector<double>{robot_state.q.begin(), robot_state.q.end()}))
      .Times(0);
  ASSERT_EQ(default_franka_hardware_interface.write(time, duration),
            hardware_interface::return_type::OK);
  testing::Mock::VerifyAndClearExpectations(default_mock_robot.get());

  // After read provides current state, write should send it
  EXPECT_CALL(*default_mock_robot, readOnce()).WillOnce(testing::Return(robot_state));
  EXPECT_CALL(*default_mock_robot,
              writeOnce(std::vector<double>{robot_state.q.begin(), robot_state.q.end()}))
      .Times(1);
  default_franka_hardware_interface.read(time, duration);
  ASSERT_EQ(default_franka_hardware_interface.write(time, duration),
            hardware_interface::return_type::OK);
}

TEST_F(FrankaHardwareInterfaceTest,
       givenEffortModeActive_whenModeSwitchToNone_activeModeIsNoneBeforeStopRobot) {
  // A throw in stopRobot() or initialize*Interface() must leave the mode at None.
  franka::RobotState robot_state;
  MockModel mock_model;
  MockModel* model_address = &mock_model;

  EXPECT_CALL(*default_mock_robot, getModel()).WillRepeatedly(testing::Return(model_address));
  EXPECT_CALL(*default_mock_robot, readOnce()).WillRepeatedly(testing::Return(robot_state));
  EXPECT_CALL(*default_mock_robot, initializeTorqueInterface());
  EXPECT_CALL(*default_mock_robot, stopRobot()).Times(testing::AnyNumber());

  std::vector<std::string> start_interface;
  for (size_t i = 0; i < default_hardware_info.joints.size(); i++) {
    start_interface.push_back(k_robot_type + "_" + k_joint_name + std::to_string(i + 1) + "/" +
                              k_effort_controller);
  }
  std::vector<std::string> stop_interface = {};

  // Activate effort mode
  default_franka_hardware_interface.prepare_command_mode_switch(start_interface, stop_interface);
  default_franka_hardware_interface.perform_command_mode_switch(start_interface, stop_interface);
  testing::Mock::VerifyAndClearExpectations(default_mock_robot.get());

  // Switch effort -> None: stopRobot() must already observe active_mode_ == None.
  EXPECT_CALL(*default_mock_robot, stopRobot()).WillOnce(testing::InvokeWithoutArgs([&]() {
    EXPECT_EQ(default_franka_hardware_interface.getActiveMode(),
              franka_hardware::ControlInterface::None);
  }));

  default_franka_hardware_interface.prepare_command_mode_switch(stop_interface, start_interface);
  ASSERT_EQ(default_franka_hardware_interface.perform_command_mode_switch(stop_interface,
                                                                          start_interface),
            hardware_interface::return_type::OK);
}

TEST_F(FrankaHardwareInterfaceTest,
       givenCommandModeSwitchInProgress_whenReadWriteCalled_thenCycleSkippedWithoutRobotTraffic) {
  // stopRobot() blocks under control_mutex_; read()/write() issued after its signal must skip.
  franka::RobotState robot_state;
  MockModel mock_model;
  MockModel* model_address = &mock_model;

  EXPECT_CALL(*default_mock_robot, getModel()).WillRepeatedly(testing::Return(model_address));
  EXPECT_CALL(*default_mock_robot, readOnce()).WillRepeatedly(testing::Return(robot_state));
  EXPECT_CALL(*default_mock_robot, initializeTorqueInterface());
  EXPECT_CALL(*default_mock_robot, stopRobot()).Times(testing::AnyNumber());

  std::vector<std::string> start_interface;
  for (size_t i = 0; i < default_hardware_info.joints.size(); i++) {
    start_interface.push_back(k_robot_type + "_" + k_joint_name + std::to_string(i + 1) + "/" +
                              k_effort_controller);
  }
  std::vector<std::string> stop_interface = {};

  default_franka_hardware_interface.prepare_command_mode_switch(start_interface, stop_interface);
  default_franka_hardware_interface.perform_command_mode_switch(start_interface, stop_interface);
  testing::Mock::VerifyAndClearExpectations(default_mock_robot.get());

  std::mutex handshake_mutex;
  std::condition_variable stop_entered_cv;
  std::condition_variable proceed_cv;
  bool stop_entered = false;
  bool proceed = false;

  EXPECT_CALL(*default_mock_robot, stopRobot()).WillOnce(testing::InvokeWithoutArgs([&]() {
    {
      std::lock_guard<std::mutex> handshake_lock(handshake_mutex);
      stop_entered = true;
    }
    stop_entered_cv.notify_one();
    std::unique_lock<std::mutex> handshake_lock(handshake_mutex);
    proceed_cv.wait(handshake_lock, [&]() { return proceed; });
  }));
  EXPECT_CALL(*default_mock_robot, readOnce()).Times(0);
  EXPECT_CALL(*default_mock_robot, writeOnce(testing::_)).Times(0);

  const auto time = rclcpp::Time(0, 0);
  const auto duration = rclcpp::Duration(0, 0);

  auto switch_result = hardware_interface::return_type::ERROR;
  std::thread switch_thread([&]() {
    default_franka_hardware_interface.prepare_command_mode_switch(stop_interface, start_interface);
    switch_result = default_franka_hardware_interface.perform_command_mode_switch(stop_interface,
                                                                                  start_interface);
  });

  // Bounded wait: a blocking-lock regression fails here instead of hanging ctest.
  {
    std::unique_lock<std::mutex> handshake_lock(handshake_mutex);
    stop_entered_cv.wait(handshake_lock, [&]() { return stop_entered; });
  }
  auto cycle = std::async(std::launch::async, [&]() {
    return std::make_pair(default_franka_hardware_interface.read(time, duration),
                          default_franka_hardware_interface.write(time, duration));
  });
  const bool cycle_returned = cycle.wait_for(std::chrono::seconds(2)) == std::future_status::ready;
  {  // Release the switch unconditionally so a failure cannot deadlock teardown.
    std::lock_guard<std::mutex> handshake_lock(handshake_mutex);
    proceed = true;
  }
  proceed_cv.notify_one();
  switch_thread.join();
  ASSERT_TRUE(cycle_returned) << "read()/write() blocked on control_mutex_ during a mode switch";
  const auto [cycle_read, cycle_write] = cycle.get();
  EXPECT_EQ(cycle_read, hardware_interface::return_type::OK);
  EXPECT_EQ(cycle_write, hardware_interface::return_type::OK);

  ASSERT_EQ(switch_result, hardware_interface::return_type::OK);
}

TEST_F(FrankaHardwareInterfaceTest,
       givenSyncReadSwitchOrder_whenWriteCalled_thenFirstWriteSkippedUntilFreshRead) {
  // Single-threaded: the try-lock never fails, so only the stale mark can skip write().
  franka::RobotState robot_state;
  MockModel mock_model;
  MockModel* model_address = &mock_model;

  EXPECT_CALL(*default_mock_robot, getModel()).WillRepeatedly(testing::Return(model_address));
  EXPECT_CALL(*default_mock_robot, readOnce()).WillRepeatedly(testing::Return(robot_state));
  EXPECT_CALL(*default_mock_robot, stopRobot()).Times(testing::AnyNumber());
  EXPECT_CALL(*default_mock_robot, initializeTorqueInterface());

  ASSERT_EQ(default_franka_hardware_interface.on_activate(rclcpp_lifecycle::State()),
            CallbackReturn::SUCCESS);

  std::vector<std::string> start_interface;
  for (size_t i = 0; i < default_hardware_info.joints.size(); i++) {
    start_interface.push_back(k_robot_type + "_" + k_joint_name + std::to_string(i + 1) + "/" +
                              k_effort_controller);
  }
  std::vector<std::string> stop_interface = {};

  const auto time = rclcpp::Time(0, 0);
  const auto duration = rclcpp::Duration(0, 0);

  ASSERT_EQ(default_franka_hardware_interface.read(time, duration),
            hardware_interface::return_type::OK);

  default_franka_hardware_interface.prepare_command_mode_switch(start_interface, stop_interface);
  ASSERT_EQ(default_franka_hardware_interface.perform_command_mode_switch(start_interface,
                                                                          stop_interface),
            hardware_interface::return_type::OK);
  testing::Mock::VerifyAndClearExpectations(default_mock_robot.get());

  EXPECT_CALL(*default_mock_robot, writeOnce(testing::_)).Times(0);
  ASSERT_EQ(default_franka_hardware_interface.write(time, duration),
            hardware_interface::return_type::OK);
  testing::Mock::VerifyAndClearExpectations(default_mock_robot.get());

  EXPECT_CALL(*default_mock_robot, getModel()).WillRepeatedly(testing::Return(model_address));
  EXPECT_CALL(*default_mock_robot, readOnce()).WillRepeatedly(testing::Return(robot_state));
  EXPECT_CALL(*default_mock_robot, writeOnce(testing::_)).Times(1);
  ASSERT_EQ(default_franka_hardware_interface.read(time, duration),
            hardware_interface::return_type::OK);
  ASSERT_EQ(default_franka_hardware_interface.write(time, duration),
            hardware_interface::return_type::OK);
}

TEST_F(FrankaHardwareInterfaceTest,
       givenReadSkippedDuringSwitch_whenWriteCalled_thenWriteSkippedUntilFreshRead) {
  // initializeTorqueInterface() blocks under control_mutex_; a read() after its signal skips.
  franka::RobotState robot_state;
  MockModel mock_model;
  MockModel* model_address = &mock_model;

  EXPECT_CALL(*default_mock_robot, getModel()).WillRepeatedly(testing::Return(model_address));
  EXPECT_CALL(*default_mock_robot, readOnce()).WillRepeatedly(testing::Return(robot_state));
  EXPECT_CALL(*default_mock_robot, stopRobot()).Times(testing::AnyNumber());

  ASSERT_EQ(default_franka_hardware_interface.on_activate(rclcpp_lifecycle::State()),
            CallbackReturn::SUCCESS);
  testing::Mock::VerifyAndClearExpectations(default_mock_robot.get());

  std::mutex handshake_mutex;
  std::condition_variable switch_entered_cv;
  std::condition_variable proceed_cv;
  bool switch_entered = false;
  bool proceed = false;

  EXPECT_CALL(*default_mock_robot, getModel()).WillRepeatedly(testing::Return(model_address));
  EXPECT_CALL(*default_mock_robot, readOnce()).Times(0);
  EXPECT_CALL(*default_mock_robot, stopRobot()).Times(testing::AnyNumber());
  EXPECT_CALL(*default_mock_robot, initializeTorqueInterface())
      .WillOnce(testing::InvokeWithoutArgs([&]() {
        {
          std::lock_guard<std::mutex> handshake_lock(handshake_mutex);
          switch_entered = true;
        }
        switch_entered_cv.notify_one();
        std::unique_lock<std::mutex> handshake_lock(handshake_mutex);
        proceed_cv.wait(handshake_lock, [&]() { return proceed; });
      }));

  std::vector<std::string> start_interface;
  for (size_t i = 0; i < default_hardware_info.joints.size(); i++) {
    start_interface.push_back(k_robot_type + "_" + k_joint_name + std::to_string(i + 1) + "/" +
                              k_effort_controller);
  }
  std::vector<std::string> stop_interface = {};

  auto switch_result = hardware_interface::return_type::ERROR;
  std::thread switch_thread([&]() {
    default_franka_hardware_interface.prepare_command_mode_switch(start_interface, stop_interface);
    switch_result = default_franka_hardware_interface.perform_command_mode_switch(start_interface,
                                                                                  stop_interface);
  });

  const auto time = rclcpp::Time(0, 0);
  const auto duration = rclcpp::Duration(0, 0);

  {
    std::unique_lock<std::mutex> handshake_lock(handshake_mutex);
    switch_entered_cv.wait(handshake_lock, [&]() { return switch_entered; });
  }
  // Bounded wait: a blocking-lock regression fails here instead of hanging ctest.
  auto skipped_read = std::async(
      std::launch::async, [&]() { return default_franka_hardware_interface.read(time, duration); });
  const bool read_returned =
      skipped_read.wait_for(std::chrono::seconds(2)) == std::future_status::ready;
  {  // Release the switch unconditionally so a failure cannot deadlock teardown.
    std::lock_guard<std::mutex> handshake_lock(handshake_mutex);
    proceed = true;
  }
  proceed_cv.notify_one();
  switch_thread.join();
  ASSERT_TRUE(read_returned) << "read() blocked on control_mutex_ during a mode switch";
  ASSERT_EQ(skipped_read.get(), hardware_interface::return_type::OK);
  ASSERT_EQ(switch_result, hardware_interface::return_type::OK);
  testing::Mock::VerifyAndClearExpectations(default_mock_robot.get());

  EXPECT_CALL(*default_mock_robot, getModel()).WillRepeatedly(testing::Return(model_address));
  EXPECT_CALL(*default_mock_robot, readOnce()).WillRepeatedly(testing::Return(robot_state));
  EXPECT_CALL(*default_mock_robot, writeOnce(testing::_)).Times(0);
  ASSERT_EQ(default_franka_hardware_interface.write(time, duration),
            hardware_interface::return_type::OK);
  testing::Mock::VerifyAndClearExpectations(default_mock_robot.get());

  EXPECT_CALL(*default_mock_robot, getModel()).WillRepeatedly(testing::Return(model_address));
  EXPECT_CALL(*default_mock_robot, readOnce()).WillRepeatedly(testing::Return(robot_state));
  EXPECT_CALL(*default_mock_robot, writeOnce(testing::_)).Times(1);
  ASSERT_EQ(default_franka_hardware_interface.read(time, duration),
            hardware_interface::return_type::OK);
  ASSERT_EQ(default_franka_hardware_interface.write(time, duration),
            hardware_interface::return_type::OK);
}

TEST_F(FrankaHardwareInterfaceTest, givenRuntimeErrorDuringWrite_whenWriteCalled_thenReturnsError) {
  franka::RobotState robot_state;
  robot_state.q = std::array<double, 7>{0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7};
  robot_state.dq = std::array<double, 7>{1.1, 1.2, 1.3, 1.4, 1.5, 1.6, 1.7};
  robot_state.tau_J = std::array<double, 7>{2.1, 2.2, 2.3, 2.4, 2.5, 2.6, 2.7};
  MockModel mock_model;
  MockModel* model_address = &mock_model;
  auto expected_positions = std::vector<double>{robot_state.q.begin(), robot_state.q.end()};

  EXPECT_CALL(*default_mock_robot, stopRobot()).Times(testing::AnyNumber());
  EXPECT_CALL(*default_mock_robot, getModel()).WillRepeatedly(testing::Return(model_address));
  EXPECT_CALL(*default_mock_robot, readOnce()).WillRepeatedly(testing::Return(robot_state));
  EXPECT_CALL(*default_mock_robot, initializeJointPositionInterface());

  ASSERT_EQ(default_franka_hardware_interface.on_activate(rclcpp_lifecycle::State()),
            CallbackReturn::SUCCESS);

  std::vector<std::string> start_interface;
  for (size_t i = 0; i < default_hardware_info.joints.size(); i++) {
    start_interface.push_back(k_robot_type + "_" + k_joint_name + std::to_string(i + 1) + "/" +
                              k_position_controller);
  }
  std::vector<std::string> stop_interface = {};
  default_franka_hardware_interface.prepare_command_mode_switch(start_interface, stop_interface);
  default_franka_hardware_interface.perform_command_mode_switch(start_interface, stop_interface);
  testing::Mock::VerifyAndClearExpectations(default_mock_robot.get());

  EXPECT_CALL(*default_mock_robot, getModel()).WillRepeatedly(testing::Return(model_address));
  EXPECT_CALL(*default_mock_robot, readOnce()).WillRepeatedly(testing::Return(robot_state));
  EXPECT_CALL(*default_mock_robot, stopRobot()).Times(0);
  EXPECT_CALL(*default_mock_robot, writeOnce(expected_positions))
      .Times(1)
      .WillOnce(testing::Throw(std::runtime_error("Control hasn't been started")));

  auto time = rclcpp::Time(0, 0);
  auto duration = rclcpp::Duration(0, 0);
  ASSERT_EQ(default_franka_hardware_interface.read(time, duration),
            hardware_interface::return_type::OK);
  ASSERT_EQ(default_franka_hardware_interface.write(time, duration),
            hardware_interface::return_type::ERROR);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(0, nullptr);
  const auto ret = RUN_ALL_TESTS();
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return ret;
}

INSTANTIATE_TEST_SUITE_P(FrankaHardwareTests,
                         FrankaHardwareInterfaceTest,
                         ::testing::Values(k_velocity_controller,
                                           k_effort_controller,
                                           k_position_controller));
