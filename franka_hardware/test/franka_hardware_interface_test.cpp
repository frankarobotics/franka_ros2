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
#include <bit>
#include <cmath>
#include <condition_variable>
#include <exception>
#include <future>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <shared_mutex>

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

  // Wraps the driver in hardware_interface::System, as the real resource_manager does, and
  // exports and configures interfaces exactly once so cached handles are populated.
  auto InitializeHardwareComponent(const hardware_interface::HardwareInfo& hardware_info)
      -> rclcpp_lifecycle::State {
    auto initialized = makeInitializedSystem(std::move(franka_driver_), hardware_info);
    hw_ = std::move(initialized.system);
    exported_state_interfaces_ = std::move(initialized.state_interfaces);
    exported_command_interfaces_ = std::move(initialized.command_interfaces);
    return initialized.state;
  }

 protected:
  std::string robot_type{"fr3"};
  std::shared_ptr<MockRobot> default_mock_robot = std::make_shared<MockRobot>();
  hardware_interface::HardwareInfo default_hardware_info;

  // franka_driver_ is moved into hw_ in InitializeHardwareComponent().
  // default_franka_hardware_interface stays a valid reference to the underlying object owned by
  // hw_, allowing tests to invoke driver methods directly without the wrapper's lifecycle-state
  // gating.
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
    for (size_t joint_index = 0; joint_index < k_number_of_joints; ++joint_index) {
      const std::string joint_name =
          robot_type_name + "_" + k_joint_name + std::to_string(joint_index + 1);

      auto position = findStateInterface(states, joint_name + "/" + k_position_controller);
      ASSERT_NE(position, nullptr) << "Missing: " << joint_name << "/position";
      EXPECT_NEAR(position->get_optional().value_or(-1.0), expected.q.at(joint_index), k_EPS);

      auto velocity = findStateInterface(states, joint_name + "/" + k_velocity_controller);
      ASSERT_NE(velocity, nullptr) << "Missing: " << joint_name << "/velocity";
      EXPECT_NEAR(velocity->get_optional().value_or(-1.0), expected.dq.at(joint_index), k_EPS);

      auto effort = findStateInterface(states, joint_name + "/" + k_effort_controller);
      ASSERT_NE(effort, nullptr) << "Missing: " << joint_name << "/effort";
      EXPECT_NEAR(effort->get_optional().value_or(-1.0), expected.tau_J.at(joint_index), k_EPS);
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

// These two tests exercise on_init() directly on a standalone driver instance rather than the
// fixture's default_franka_hardware_interface, which has already been through initialize() and
// export_*_interfaces() via hw_ in SetUp().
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

  // Verify joint state interfaces exist with correct initial values
  for (size_t i = 1; i <= k_number_of_joints; i++) {
    const std::string joint_name = robot_type + "_" + k_joint_name + std::to_string(i);

    auto pos = findStateInterface(states, joint_name + "/" + k_position_controller);
    ASSERT_NE(pos, nullptr) << "Missing: " << joint_name << "/position";
    ASSERT_EQ(pos->get_optional().value_or(-1.0), 0.0);

    auto vel = findStateInterface(states, joint_name + "/" + k_velocity_controller);
    ASSERT_NE(vel, nullptr) << "Missing: " << joint_name << "/velocity";
    ASSERT_EQ(vel->get_optional().value_or(-1.0), 0.0);

    auto eff = findStateInterface(states, joint_name + "/" + k_effort_controller);
    ASSERT_NE(eff, nullptr) << "Missing: " << joint_name << "/effort";
    ASSERT_EQ(eff->get_optional().value_or(-1.0), 0.0);
  }

  // Verify special interfaces exist
  ASSERT_NE(findStateInterface(states, robot_type + "/robot_state"), nullptr);
  ASSERT_NE(findStateInterface(states, robot_type + "/robot_model"), nullptr);
  ASSERT_NE(findStateInterface(states, robot_type + "/robot_time"), nullptr);

  // Verify F/T sensor interfaces exist
  const std::string sensor_name = robot_type + "_tcp";
  ASSERT_NE(findStateInterface(states, sensor_name + "/force.x"), nullptr);
  ASSERT_NE(findStateInterface(states, sensor_name + "/force.y"), nullptr);
  ASSERT_NE(findStateInterface(states, sensor_name + "/force.z"), nullptr);
  ASSERT_NE(findStateInterface(states, sensor_name + "/torque.x"), nullptr);
  ASSERT_NE(findStateInterface(states, sensor_name + "/torque.y"), nullptr);
  ASSERT_NE(findStateInterface(states, sensor_name + "/torque.z"), nullptr);

  // Verify total number of interfaces
  ASSERT_EQ(states.size(), kStateInterfaceSize);
}

TEST_F(
    FrankaHardwareInterfaceTest,
    given_that_the_robot_interfaces_are_set_when_call_export_state_interface_robot_model_interface_exists) {
  auto states = readAndExportStates();
  MockModel* model_address = &mock_model_;

  const auto robot_model_state = findStateInterface(states, "fr3/robot_model");
  ASSERT_NE(robot_model_state, nullptr);
  ASSERT_TRUE(robot_model_state->get_optional().has_value());
  EXPECT_EQ(std::bit_cast<MockModel*>(robot_model_state->get_optional().value()), model_address);
}

TEST_F(
    FrankaHardwareInterfaceTest,
    given_that_the_robot_interfaces_are_set_when_call_export_state_interface_robot_state_interface_exists) {
  using StateBox = realtime_tools::RealtimeThreadSafeBox<franka::RobotState>;
  const auto robot_state_before_read =
      findStateInterface(exported_state_interfaces_, "fr3/robot_state");
  ASSERT_NE(robot_state_before_read, nullptr);
  ASSERT_TRUE(robot_state_before_read->get_optional().has_value());
  // Seeded in on_configure() even before the first read().
  const auto* box_before_read =
      std::bit_cast<const StateBox*>(robot_state_before_read->get_optional().value());
  ASSERT_NE(box_before_read, nullptr);

  franka::RobotState expected_state;
  expected_state.q = {0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7};
  auto states = readAndExportStates(expected_state);

  const auto robot_state_state = findStateInterface(states, "fr3/robot_state");
  ASSERT_NE(robot_state_state, nullptr);
  ASSERT_TRUE(robot_state_state->get_optional().has_value());

  // The state interface exports a pointer to the RealtimeThreadSafeBox.
  const auto* box_after_read =
      std::bit_cast<const StateBox*>(robot_state_state->get_optional().value());
  EXPECT_EQ(box_after_read, box_before_read);
  EXPECT_EQ(box_after_read->get().q, expected_state.q);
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
    const auto state = findStateInterface(states, interface_names[i]);
    ASSERT_NE(state, nullptr) << "Missing: " << interface_names[i];
    EXPECT_NEAR(state->get_optional().value_or(0.0), robot_state.K_F_ext_hat_K[i], k_EPS)
        << "Value mismatch for " << interface_names[i];
  }
}

TEST_F(FrankaHardwareInterfaceTest,
       givenNoSensorInURDF_whenExportStateInterfaces_thenNoForceTorqueInterfacesRegistered) {
  // Simulate a hardware component without sensor declarations
  auto hardware_info_no_sensor = default_hardware_info;
  hardware_info_no_sensor.sensors.clear();

  auto mock_robot = std::make_shared<MockRobot>();
  auto driver = std::make_unique<franka_hardware::FrankaHardwareInterface>(mock_robot, robot_type);
  franka_hardware::FrankaHardwareInterface& hw_interface = *driver;

  auto initialized = makeInitializedSystem(std::move(driver), hardware_info_no_sensor);
  ASSERT_EQ(initialized.state.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  auto& states = initialized.state_interfaces;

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

  EXPECT_CALL(*default_mock_robot, readOnce()).WillRepeatedly(testing::Return(robot_state));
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

TEST_F(FrankaHardwareInterfaceTest,
       givenOnActivateCalled_whenInspectingExportedCommandInterfaces_thenAllHoldFiniteValues) {
  franka::RobotState robot_state;
  MockModel mock_model;
  MockModel* model_address = &mock_model;

  EXPECT_CALL(*default_mock_robot, readOnce()).WillOnce(testing::Return(robot_state));
  EXPECT_CALL(*default_mock_robot, getModel()).WillOnce(testing::Return(model_address));

  ASSERT_EQ(default_franka_hardware_interface.on_activate(rclcpp_lifecycle::State()),
            CallbackReturn::SUCCESS);

  ASSERT_FALSE(exported_command_interfaces_.empty());
  for (const auto& command_interface : exported_command_interfaces_) {
    const auto value = command_interface->get_optional();
    ASSERT_TRUE(value.has_value())
        << "Unreadable command interface: " << command_interface->get_name();
    EXPECT_TRUE(std::isfinite(*value))
        << "Non-finite value on command interface: " << command_interface->get_name();
  }
}

TEST_F(FrankaHardwareInterfaceTest,
       givenSwitchToJointPosition_whenControllerStarts_thenCommandInterfacesHoldWhereTheRobotIs) {
  franka::RobotState robot_state;
  robot_state.q = {0.1, -0.7, 0.2, -2.3, 0.3, 1.5, 0.7};
  EXPECT_CALL(*default_mock_robot, readOnce()).WillRepeatedly(testing::Return(robot_state));

  std::vector<std::string> start_interface;
  for (size_t i = 0; i < default_hardware_info.joints.size(); i++) {
    start_interface.push_back(k_robot_type + "_" + k_joint_name + std::to_string(i + 1) + "/" +
                              k_position_controller);
  }
  ASSERT_EQ(default_franka_hardware_interface.prepare_command_mode_switch(start_interface, {}),
            hardware_interface::return_type::OK);
  ASSERT_EQ(default_franka_hardware_interface.perform_command_mode_switch(start_interface, {}),
            hardware_interface::return_type::OK);

  // Controllers are activated here, before the next read()
  for (const auto& command_interface : exported_command_interfaces_) {
    const auto found =
        std::find(start_interface.begin(), start_interface.end(), command_interface->get_name());
    if (found != start_interface.end()) {
      EXPECT_DOUBLE_EQ(command_interface->get_optional().value_or(-1.0),
                       robot_state.q.at(found - start_interface.begin()))
          << command_interface->get_name();
    }
  }
}

TEST_F(FrankaHardwareInterfaceTest,
       givenRobotStopsDuringSwitchToJointPosition_whenReadCalled_thenRobotIsNotReadAgain) {
  // libfranka gives out the answer to an ended motion once: a second readOnce() waits forever
  EXPECT_CALL(*default_mock_robot, readOnce())
      .WillOnce(testing::Throw(franka::ControlException("motion aborted by reflex")));
  EXPECT_CALL(*default_mock_robot, writeOnce(testing::_)).Times(0);

  std::vector<std::string> start_interface;
  for (size_t i = 0; i < default_hardware_info.joints.size(); i++) {
    start_interface.push_back(k_robot_type + "_" + k_joint_name + std::to_string(i + 1) + "/" +
                              k_position_controller);
  }
  ASSERT_EQ(default_franka_hardware_interface.prepare_command_mode_switch(start_interface, {}),
            hardware_interface::return_type::OK);
  EXPECT_NO_THROW(
      default_franka_hardware_interface.perform_command_mode_switch(start_interface, {}));

  const auto time = rclcpp::Time(0, 0);
  const auto duration = rclcpp::Duration(0, 0);
  EXPECT_EQ(default_franka_hardware_interface.read(time, duration),
            hardware_interface::return_type::OK);
  EXPECT_EQ(default_franka_hardware_interface.write(time, duration),
            hardware_interface::return_type::DEACTIVATE);
}

TEST_F(FrankaHardwareInterfaceTest,
       givenConnectionLostDuringSwitchToJointPosition_whenSwitched_thenErrorAndControlIsClosed) {
  std::vector<std::string> start_interface;
  for (size_t i = 0; i < default_hardware_info.joints.size(); i++) {
    start_interface.push_back(k_robot_type + "_" + k_joint_name + std::to_string(i + 1) + "/" +
                              k_position_controller);
  }
  ASSERT_EQ(default_franka_hardware_interface.prepare_command_mode_switch(start_interface, {}),
            hardware_interface::return_type::OK);

  testing::InSequence sequence;
  EXPECT_CALL(*default_mock_robot, stopRobot());
  EXPECT_CALL(*default_mock_robot, initializeJointPositionInterface());
  EXPECT_CALL(*default_mock_robot, readOnce())
      .WillOnce(testing::Throw(franka::NetworkException("connection lost")));
  EXPECT_CALL(*default_mock_robot, stopRobot());
  EXPECT_EQ(default_franka_hardware_interface.perform_command_mode_switch(start_interface, {}),
            hardware_interface::return_type::ERROR);
}

TEST_P(FrankaHardwareInterfaceTest,
       givenJointCommandModeActive_whenCommandInterfacesWritten_thenWriteOnceReceivesValues) {
  const std::string command_interface_type = GetParam();
  const std::vector<double> expected_commands{0.11, -0.22, 0.33, -0.44, 0.55, -0.66, 0.77};

  franka::RobotState robot_state;
  MockModel mock_model;
  MockModel* model_address = &mock_model;

  EXPECT_CALL(*default_mock_robot, stopRobot()).Times(testing::AnyNumber());
  EXPECT_CALL(*default_mock_robot, getModel()).WillRepeatedly(testing::Return(model_address));
  EXPECT_CALL(*default_mock_robot, readOnce()).WillRepeatedly(testing::Return(robot_state));
  if (command_interface_type == k_effort_controller) {
    EXPECT_CALL(*default_mock_robot, initializeTorqueInterface());
  } else if (command_interface_type == k_velocity_controller) {
    EXPECT_CALL(*default_mock_robot, initializeJointVelocityInterface());
  } else if (command_interface_type == k_position_controller) {
    EXPECT_CALL(*default_mock_robot, initializeJointPositionInterface());
  }

  std::vector<std::string> start_interface;
  for (size_t i = 0; i < default_hardware_info.joints.size(); i++) {
    start_interface.push_back(k_robot_type + "_" + k_joint_name + std::to_string(i + 1) + "/" +
                              command_interface_type);
  }
  const std::vector<std::string> stop_interface = {};

  ASSERT_EQ(default_franka_hardware_interface.prepare_command_mode_switch(start_interface,
                                                                          stop_interface),
            hardware_interface::return_type::OK);
  ASSERT_EQ(default_franka_hardware_interface.perform_command_mode_switch(start_interface,
                                                                          stop_interface),
            hardware_interface::return_type::OK);

  const auto time = rclcpp::Time(0, 0);
  const auto duration = rclcpp::Duration(0, 0);
  ASSERT_EQ(default_franka_hardware_interface.read(time, duration),
            hardware_interface::return_type::OK);

  setCommandValues(exported_command_interfaces_, start_interface, expected_commands);

  EXPECT_CALL(*default_mock_robot, writeOnce(expected_commands)).Times(1);
  ASSERT_EQ(default_franka_hardware_interface.write(time, duration),
            hardware_interface::return_type::OK);
}

TEST_F(
    FrankaHardwareInterfaceTest,
    givenNonZeroEffortHandlesDuringSwitch_whenAsyncWriteSkips_thenZeroFillPreservedForFirstWriteOnce) {
  franka::RobotState robot_state;
  MockModel mock_model;
  MockModel* model_address = &mock_model;

  EXPECT_CALL(*default_mock_robot, getModel()).WillRepeatedly(testing::Return(model_address));
  EXPECT_CALL(*default_mock_robot, readOnce()).WillRepeatedly(testing::Return(robot_state));
  EXPECT_CALL(*default_mock_robot, stopRobot()).Times(testing::AnyNumber());

  ASSERT_EQ(default_franka_hardware_interface.on_activate(rclcpp_lifecycle::State()),
            CallbackReturn::SUCCESS);
  testing::Mock::VerifyAndClearExpectations(default_mock_robot.get());

  // Pre-populate exported effort handles with non-zero stale torques from a previous controller.
  std::vector<std::string> start_interface;
  std::vector<double> stale_torques;
  for (size_t i = 0; i < default_hardware_info.joints.size(); ++i) {
    start_interface.push_back(k_robot_type + "_" + k_joint_name + std::to_string(i + 1) + "/" +
                              k_effort_controller);
    stale_torques.push_back(5.0 + static_cast<double>(i));
  }
  setCommandValues(exported_command_interfaces_, start_interface, stale_torques);

  std::mutex handshake_mutex;
  std::condition_variable switch_entered_cv;
  std::condition_variable proceed_cv;
  bool switch_entered = false;
  bool proceed = false;

  EXPECT_CALL(*default_mock_robot, getModel()).WillRepeatedly(testing::Return(model_address));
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

  const std::vector<std::string> stop_interface = {};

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
  // Concurrent write() while initializeTorqueInterface() holds control_mutex_ must skip without
  // pulling the stale non-zero handle values into hw_effort_commands_.
  auto skipped_write = std::async(std::launch::async, [&]() {
    return default_franka_hardware_interface.write(time, duration);
  });
  const bool write_returned =
      skipped_write.wait_for(std::chrono::seconds(2)) == std::future_status::ready;
  {
    std::lock_guard<std::mutex> handshake_lock(handshake_mutex);
    proceed = true;
  }
  proceed_cv.notify_one();
  switch_thread.join();
  ASSERT_TRUE(write_returned) << "write() blocked on control_mutex_ during a mode switch";
  ASSERT_EQ(skipped_write.get(), hardware_interface::return_type::OK);
  ASSERT_EQ(switch_result, hardware_interface::return_type::OK);
  testing::Mock::VerifyAndClearExpectations(default_mock_robot.get());

  // First post-switch read() + write() must send zeros, not the pre-switch stale torques.
  EXPECT_CALL(*default_mock_robot, getModel()).WillRepeatedly(testing::Return(model_address));
  EXPECT_CALL(*default_mock_robot, readOnce()).WillOnce(testing::Return(robot_state));
  EXPECT_CALL(*default_mock_robot, writeOnce(std::vector<double>{0, 0, 0, 0, 0, 0, 0})).Times(1);
  ASSERT_EQ(default_franka_hardware_interface.read(time, duration),
            hardware_interface::return_type::OK);
  ASSERT_EQ(default_franka_hardware_interface.write(time, duration),
            hardware_interface::return_type::OK);
}

TEST_F(FrankaHardwareInterfaceTest,
       givenMoreJointsThanSupportedInURDF_whenOnInitCalled_thenReturnsError) {
  auto hardware_info_extra_joint = default_hardware_info;
  hardware_info_extra_joint.joints.push_back(hardware_info_extra_joint.joints.front());

  auto standalone_mock_robot = std::make_shared<MockRobot>();
  franka_hardware::FrankaHardwareInterface standalone_interface{standalone_mock_robot, robot_type};
  ASSERT_EQ(standalone_interface.on_init(hardware_info_extra_joint), CallbackReturn::ERROR);
}

TEST_F(FrankaHardwareInterfaceTest,
       givenOutOfBoundsGpioIndexInURDF_whenOnInitCalled_thenReturnsError) {
  auto hardware_info_bad_gpio = default_hardware_info;
  ASSERT_FALSE(hardware_info_bad_gpio.gpios.empty());
  hardware_info_bad_gpio.gpios.front().parameters["index"] = "99";

  auto standalone_mock_robot = std::make_shared<MockRobot>();
  franka_hardware::FrankaHardwareInterface standalone_interface{standalone_mock_robot, robot_type};
  ASSERT_EQ(standalone_interface.on_init(hardware_info_bad_gpio), CallbackReturn::ERROR);
}

TEST_F(
    FrankaHardwareInterfaceTest,
    givenOmittedJointEffortStateInterfaceInURDF_whenConfigured_thenSucceedsAndExportsOnlyDeclared) {
  auto hardware_info_omitted_effort = default_hardware_info;
  ASSERT_FALSE(hardware_info_omitted_effort.joints.empty());
  const std::string first_joint_name = hardware_info_omitted_effort.joints.front().name;
  hardware_info_omitted_effort.joints.front().state_interfaces.pop_back();

  auto standalone_mock_robot = std::make_shared<MockRobot>();
  auto driver =
      std::make_unique<franka_hardware::FrankaHardwareInterface>(standalone_mock_robot, robot_type);
  franka_hardware::FrankaHardwareInterface& hw_interface = *driver;
  auto initialized = makeInitializedSystem(std::move(driver), hardware_info_omitted_effort);
  ASSERT_EQ(initialized.state.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  EXPECT_NE(findStateInterface(initialized.state_interfaces,
                               first_joint_name + "/" + k_position_controller),
            nullptr);
  EXPECT_NE(findStateInterface(initialized.state_interfaces,
                               first_joint_name + "/" + k_velocity_controller),
            nullptr);
  EXPECT_EQ(findStateInterface(initialized.state_interfaces,
                               first_joint_name + "/" + k_effort_controller),
            nullptr);

  franka::RobotState robot_state;
  robot_state.q.at(0) = 0.42;
  robot_state.dq.at(0) = -0.15;
  MockModel mock_model;
  EXPECT_CALL(*standalone_mock_robot, getModel()).WillOnce(testing::Return(&mock_model));
  EXPECT_CALL(*standalone_mock_robot, readOnce()).WillOnce(testing::Return(robot_state));

  ASSERT_EQ(hw_interface.read(rclcpp::Time(0, 0), rclcpp::Duration(0, 0)),
            hardware_interface::return_type::OK);
  EXPECT_NEAR(findStateInterface(initialized.state_interfaces,
                                 first_joint_name + "/" + k_position_controller)
                  ->get_optional()
                  .value_or(0.0),
              0.42, k_EPS);
  EXPECT_NEAR(findStateInterface(initialized.state_interfaces,
                                 first_joint_name + "/" + k_velocity_controller)
                  ->get_optional()
                  .value_or(0.0),
              -0.15, k_EPS);
}

TEST_F(FrankaHardwareInterfaceTest,
       givenUnsupportedJointStateInterfaceInURDF_whenOnInitCalled_thenReturnsError) {
  auto hardware_info_bad_state = default_hardware_info;
  ASSERT_FALSE(hardware_info_bad_state.joints.empty());
  hardware_interface::InterfaceInfo unsupported_state;
  unsupported_state.name = hardware_interface::HW_IF_ACCELERATION;
  hardware_info_bad_state.joints.front().state_interfaces.push_back(unsupported_state);

  auto standalone_mock_robot = std::make_shared<MockRobot>();
  franka_hardware::FrankaHardwareInterface standalone_interface{standalone_mock_robot, robot_type};
  ASSERT_EQ(standalone_interface.on_init(hardware_info_bad_state), CallbackReturn::ERROR);
}

TEST_F(
    FrankaHardwareInterfaceTest,
    givenTmrHardwareInfo_whenConfiguredReadAndCartesianVelocityWritten_thenUpdatesStatesAndWritesCommand) {
  static constexpr size_t kTmrDriveJointCount = 4;
  const std::string tmr_robot_type{"tmrv0_2"};

  hardware_interface::HardwareInfo tmr_info;
  tmr_info.name = "TmrHardware";
  tmr_info.type = "system";
  tmr_info.hardware_parameters["version"] = "1.1.0";
  tmr_info.hardware_parameters["robot_ip"] = "172.16.0.2";
  tmr_info.hardware_parameters["robot_type"] = tmr_robot_type;

  for (size_t i = 0; i < kTmrDriveJointCount; ++i) {
    hardware_interface::ComponentInfo joint;
    joint.name = tmr_robot_type + "_joint_" + std::to_string(i);
    hardware_interface::InterfaceInfo cmd_info;
    cmd_info.name =
        (i % 2 == 0) ? hardware_interface::HW_IF_POSITION : hardware_interface::HW_IF_VELOCITY;
    joint.command_interfaces.push_back(cmd_info);

    hardware_interface::InterfaceInfo pos_state;
    pos_state.name = hardware_interface::HW_IF_POSITION;
    pos_state.initial_value = "0.0";
    joint.state_interfaces.push_back(pos_state);

    hardware_interface::InterfaceInfo vel_state;
    vel_state.name = hardware_interface::HW_IF_VELOCITY;
    vel_state.initial_value = "0.0";
    joint.state_interfaces.push_back(vel_state);

    tmr_info.joints.push_back(joint);
  }

  const std::array<std::string, 6> cartesian_velocity_axes{"vx", "vy", "vz", "wx", "wy", "wz"};
  std::vector<std::string> cartesian_velocity_interface_names;
  for (size_t i = 0; i < cartesian_velocity_axes.size(); ++i) {
    hardware_interface::ComponentInfo gpio;
    gpio.name = cartesian_velocity_axes.at(i);
    gpio.parameters["index"] = std::to_string(i);
    hardware_interface::InterfaceInfo cmd_info;
    cmd_info.name = "cartesian_velocity";
    gpio.command_interfaces.push_back(cmd_info);
    tmr_info.gpios.push_back(gpio);
    cartesian_velocity_interface_names.push_back(gpio.name + "/cartesian_velocity");
  }

  auto tmr_mock_robot = std::make_shared<MockRobot>();
  auto driver =
      std::make_unique<franka_hardware::FrankaHardwareInterface>(tmr_mock_robot, tmr_robot_type);
  franka_hardware::FrankaHardwareInterface& tmr_hw = *driver;
  auto initialized = makeInitializedSystem(std::move(driver), tmr_info);
  ASSERT_EQ(initialized.state.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  franka::RobotState robot_state;
  robot_state.q = {0.1, 0.2, 0.3, 0.4, 0.0, 0.0, 0.0};
  robot_state.dq = {-0.1, -0.2, -0.3, -0.4, 0.0, 0.0, 0.0};
  MockModel mock_model;
  EXPECT_CALL(*tmr_mock_robot, getModel()).WillRepeatedly(testing::Return(&mock_model));
  EXPECT_CALL(*tmr_mock_robot, readOnce()).WillRepeatedly(testing::Return(robot_state));
  EXPECT_CALL(*tmr_mock_robot, stopRobot()).Times(testing::AnyNumber());
  EXPECT_CALL(*tmr_mock_robot, initializeCartesianVelocityInterface());

  ASSERT_EQ(tmr_hw.on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);

  for (size_t i = 0; i < kTmrDriveJointCount; ++i) {
    const std::string joint_name = tmr_robot_type + "_joint_" + std::to_string(i);
    const auto pos_handle =
        findStateInterface(initialized.state_interfaces, joint_name + "/position");
    const auto vel_handle =
        findStateInterface(initialized.state_interfaces, joint_name + "/velocity");
    const auto eff_handle =
        findStateInterface(initialized.state_interfaces, joint_name + "/effort");
    ASSERT_NE(pos_handle, nullptr);
    ASSERT_NE(vel_handle, nullptr);
    EXPECT_EQ(eff_handle, nullptr);
    EXPECT_NEAR(pos_handle->get_optional().value_or(0.0), robot_state.q.at(i), k_EPS);
    EXPECT_NEAR(vel_handle->get_optional().value_or(0.0), robot_state.dq.at(i), k_EPS);
  }

  const std::vector<std::string> stop_interface = {};
  ASSERT_EQ(tmr_hw.prepare_command_mode_switch(cartesian_velocity_interface_names, stop_interface),
            hardware_interface::return_type::OK);
  ASSERT_EQ(tmr_hw.perform_command_mode_switch(cartesian_velocity_interface_names, stop_interface),
            hardware_interface::return_type::OK);

  const auto time = rclcpp::Time(0, 0);
  const auto duration = rclcpp::Duration(0, 0);
  ASSERT_EQ(tmr_hw.read(time, duration), hardware_interface::return_type::OK);

  const std::vector<double> expected_cartesian_velocity{0.25, -0.15, 0.0, 0.0, 0.0, 0.35};
  setCommandValues(initialized.command_interfaces, cartesian_velocity_interface_names,
                   expected_cartesian_velocity);

  EXPECT_CALL(*tmr_mock_robot, writeOnce(expected_cartesian_velocity)).Times(1);
  ASSERT_EQ(tmr_hw.write(time, duration), hardware_interface::return_type::OK);
}

TEST_F(
    FrankaHardwareInterfaceTest,
    givenConfiguredHardware_beforeFirstRead_thenCartesianPoseStateIsIdentityAndAllStatesAreFinite) {
  static constexpr size_t kCartesianPoseSize = 16;
  for (size_t i = 0; i < kCartesianPoseSize; ++i) {
    const std::string interface_name = std::to_string(i) + "/cartesian_pose_state";
    const auto handle = findStateInterface(exported_state_interfaces_, interface_name);
    ASSERT_NE(handle, nullptr) << "Missing: " << interface_name;
    const auto value = handle->get_optional();
    ASSERT_TRUE(value.has_value()) << "Unreadable: " << interface_name;
    const double expected = (i % 5 == 0) ? 1.0 : 0.0;
    EXPECT_DOUBLE_EQ(*value, expected) << "Unexpected initial value at index " << i;
  }

  for (const auto& state : exported_state_interfaces_) {
    const auto value = state->get_optional();
    ASSERT_TRUE(value.has_value()) << "Unreadable state interface: " << state->get_name();
    if (state->get_name() == "fr3/robot_state" || state->get_name() == "fr3/robot_model") {
      continue;
    }
    EXPECT_TRUE(std::isfinite(*value))
        << "Non-finite initial value on state interface: " << state->get_name();
  }
}

TEST_F(FrankaHardwareInterfaceTest,
       givenGpioWithStateInterfaceInURDF_whenConfigured_thenSucceedsAndExportsGpioStateInterface) {
  auto hardware_info_with_gpio_state = default_hardware_info;
  ASSERT_FALSE(hardware_info_with_gpio_state.gpios.empty());
  hardware_interface::InterfaceInfo gpio_state;
  gpio_state.name = "gpio_state";
  gpio_state.initial_value = "0.0";
  hardware_info_with_gpio_state.gpios.front().state_interfaces.push_back(gpio_state);
  const std::string expected_name =
      hardware_info_with_gpio_state.gpios.front().name + "/gpio_state";

  auto standalone_mock_robot = std::make_shared<MockRobot>();
  auto driver =
      std::make_unique<franka_hardware::FrankaHardwareInterface>(standalone_mock_robot, robot_type);
  auto initialized = makeInitializedSystem(std::move(driver), hardware_info_with_gpio_state);
  ASSERT_EQ(initialized.state.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_NE(findStateInterface(initialized.state_interfaces, expected_name), nullptr);
}

TEST_F(
    FrankaHardwareInterfaceTest,
    givenContendedCommandInterfaceHandleLock_whenWriteCalled_thenSkipsWriteOnceWithoutPartialUpdate) {
  franka::RobotState robot_state;
  MockModel mock_model;
  MockModel* model_address = &mock_model;

  EXPECT_CALL(*default_mock_robot, stopRobot()).Times(testing::AnyNumber());
  EXPECT_CALL(*default_mock_robot, getModel()).WillRepeatedly(testing::Return(model_address));
  EXPECT_CALL(*default_mock_robot, readOnce()).WillRepeatedly(testing::Return(robot_state));
  EXPECT_CALL(*default_mock_robot, initializeTorqueInterface());

  std::vector<std::string> effort_interfaces;
  std::vector<std::string> position_interfaces;
  for (size_t i = 0; i < default_hardware_info.joints.size(); ++i) {
    const std::string joint_name = k_robot_type + "_" + k_joint_name + std::to_string(i + 1);
    effort_interfaces.push_back(joint_name + "/" + k_effort_controller);
    position_interfaces.push_back(joint_name + "/" + k_position_controller);
  }
  const std::vector<std::string> empty_interfaces = {};

  ASSERT_EQ(default_franka_hardware_interface.prepare_command_mode_switch(effort_interfaces,
                                                                          empty_interfaces),
            hardware_interface::return_type::OK);
  ASSERT_EQ(default_franka_hardware_interface.perform_command_mode_switch(effort_interfaces,
                                                                          empty_interfaces),
            hardware_interface::return_type::OK);

  const auto time = rclcpp::Time(0, 0);
  const auto duration = rclcpp::Duration(0, 0);
  EXPECT_CALL(*default_mock_robot, writeOnce(std::vector<double>{0, 0, 0, 0, 0, 0, 0})).Times(1);
  ASSERT_EQ(default_franka_hardware_interface.read(time, duration),
            hardware_interface::return_type::OK);
  ASSERT_EQ(default_franka_hardware_interface.write(time, duration),
            hardware_interface::return_type::OK);
  testing::Mock::VerifyAndClearExpectations(default_mock_robot.get());

  const std::vector<double> commanded_torques{1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0};
  setCommandValues(exported_command_interfaces_, effort_interfaces, commanded_torques);

  const std::string contended_name = effort_interfaces.at(3);
  auto contended_it = std::find_if(
      exported_command_interfaces_.begin(), exported_command_interfaces_.end(),
      [&contended_name](const auto& handle) { return handle->get_name() == contended_name; });
  ASSERT_NE(contended_it, exported_command_interfaces_.end());

  {
    std::unique_lock<std::shared_mutex> handle_lock((*contended_it)->get_mutex());
    EXPECT_CALL(*default_mock_robot, writeOnce(testing::_)).Times(0);
    ASSERT_EQ(default_franka_hardware_interface.write(time, duration),
              hardware_interface::return_type::OK);
  }
  testing::Mock::VerifyAndClearExpectations(default_mock_robot.get());

  // Once the handle lock is released, write() pulls the complete vector and calls writeOnce().
  EXPECT_CALL(*default_mock_robot, writeOnce(commanded_torques)).Times(1);
  ASSERT_EQ(default_franka_hardware_interface.write(time, duration),
            hardware_interface::return_type::OK);
  testing::Mock::VerifyAndClearExpectations(default_mock_robot.get());

  // Switch to JointPosition and back to Effort (which zeros hw_effort_commands_ and seeds effort
  // handles to 0) and verify that a contended write() does not partially overwrite
  // hw_effort_commands_ before a subsequent mode switch seeds handles from hw_effort_commands_.
  EXPECT_CALL(*default_mock_robot, stopRobot()).Times(testing::AnyNumber());
  EXPECT_CALL(*default_mock_robot, initializeTorqueInterface());
  EXPECT_CALL(*default_mock_robot, initializeJointPositionInterface()).Times(2);
  ASSERT_EQ(default_franka_hardware_interface.prepare_command_mode_switch(position_interfaces,
                                                                          effort_interfaces),
            hardware_interface::return_type::OK);
  ASSERT_EQ(default_franka_hardware_interface.perform_command_mode_switch(position_interfaces,
                                                                          effort_interfaces),
            hardware_interface::return_type::OK);
  ASSERT_EQ(default_franka_hardware_interface.prepare_command_mode_switch(effort_interfaces,
                                                                          position_interfaces),
            hardware_interface::return_type::OK);
  ASSERT_EQ(default_franka_hardware_interface.perform_command_mode_switch(effort_interfaces,
                                                                          position_interfaces),
            hardware_interface::return_type::OK);
  EXPECT_CALL(*default_mock_robot, getModel()).WillRepeatedly(testing::Return(model_address));
  EXPECT_CALL(*default_mock_robot, readOnce()).WillRepeatedly(testing::Return(robot_state));
  ASSERT_EQ(default_franka_hardware_interface.read(time, duration),
            hardware_interface::return_type::OK);

  setCommandValues(exported_command_interfaces_, effort_interfaces, commanded_torques);
  {
    std::unique_lock<std::shared_mutex> handle_lock((*contended_it)->get_mutex());
    EXPECT_CALL(*default_mock_robot, writeOnce(testing::_)).Times(0);
    ASSERT_EQ(default_franka_hardware_interface.write(time, duration),
              hardware_interface::return_type::OK);
  }
  // Switching Effort -> JointPosition leaves hw_effort_commands_ untouched and calls
  // seedCommandInterfaces(true), writing hw_effort_commands_ back into the effort handles.
  ASSERT_EQ(default_franka_hardware_interface.prepare_command_mode_switch(position_interfaces,
                                                                          effort_interfaces),
            hardware_interface::return_type::OK);
  ASSERT_EQ(default_franka_hardware_interface.perform_command_mode_switch(position_interfaces,
                                                                          effort_interfaces),
            hardware_interface::return_type::OK);
  for (size_t i = 0; i < 3; ++i) {
    const std::string& name = effort_interfaces.at(i);
    auto it = std::find_if(exported_command_interfaces_.begin(), exported_command_interfaces_.end(),
                           [&name](const auto& handle) { return handle->get_name() == name; });
    ASSERT_NE(it, exported_command_interfaces_.end());
    EXPECT_DOUBLE_EQ((*it)->get_optional().value_or(-1.0), 0.0)
        << "hw_effort_commands_[" << i << "] was partially mutated on contended write()";
  }
}

TEST_F(
    FrankaHardwareInterfaceTest,
    givenNonFiniteCommandWrittenBeforeFirstPostSwitchRead_whenSkippedWriteCalled_thenReturnsError) {
  EXPECT_CALL(*default_mock_robot, stopRobot()).Times(testing::AnyNumber());
  EXPECT_CALL(*default_mock_robot, initializeJointPositionInterface());
  EXPECT_CALL(*default_mock_robot, writeOnce(testing::_)).Times(0);

  std::vector<std::string> position_interfaces;
  for (size_t i = 0; i < default_hardware_info.joints.size(); ++i) {
    const std::string joint_name = k_robot_type + "_" + k_joint_name + std::to_string(i + 1);
    position_interfaces.push_back(joint_name + "/" + k_position_controller);
  }
  const std::vector<std::string> empty_interfaces = {};

  ASSERT_EQ(default_franka_hardware_interface.prepare_command_mode_switch(position_interfaces,
                                                                          empty_interfaces),
            hardware_interface::return_type::OK);
  ASSERT_EQ(default_franka_hardware_interface.perform_command_mode_switch(position_interfaces,
                                                                          empty_interfaces),
            hardware_interface::return_type::OK);

  // Write a non-finite command into an exported handle while both stale_after_switch_ and
  // needs_initial_command_ are true (before the first post-switch read()).
  std::vector<double> non_finite_commands(default_hardware_info.joints.size(), 0.0);
  non_finite_commands.at(2) = std::numeric_limits<double>::quiet_NaN();
  setCommandValues(exported_command_interfaces_, position_interfaces, non_finite_commands);

  const auto time = rclcpp::Time(0, 0);
  const auto duration = rclcpp::Duration(0, 0);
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
