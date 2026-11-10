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

#pragma once

#include <gmock/gmock.h>
#include <algorithm>
#include <exception>
#include <fstream>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>

#include <franka_hardware/franka_hardware_interface.hpp>
#include <franka_hardware/model.hpp>
#include <franka_hardware/robot.hpp>

#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/system.hpp>
#include <hardware_interface/types/hardware_component_params.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>

const std::string k_position_controller{"position"};
const std::string k_velocity_controller{"velocity"};
const std::string k_effort_controller{"effort"};
const std::string k_joint_name{"joint"};
const std::string k_robot_type{"fr3"};
const size_t k_number_of_joints{7};
const double k_EPS{1e-5};

struct InitializedHardwareSystem {
  std::unique_ptr<hardware_interface::System> system;
  rclcpp_lifecycle::State state;
  std::vector<hardware_interface::StateInterface::ConstSharedPtr> state_interfaces;
  std::vector<hardware_interface::CommandInterface::SharedPtr> command_interfaces;
};

/**
 * Wraps a hardware driver in `hardware_interface::System`, runs `initialize()`, exports state and
 * command interfaces, and transitions through `configure()` as `ResourceManager` does.
 *
 * @param driver Hardware component interface instance to move into the `System` wrapper
 * @param hardware_info Parsed URDF hardware info
 * @return InitializedHardwareSystem The wrapped system, resulting lifecycle state, and exported
 *   interfaces
 */
inline auto makeInitializedSystem(std::unique_ptr<hardware_interface::SystemInterface> driver,
                                  const hardware_interface::HardwareInfo& hardware_info)
    -> InitializedHardwareSystem {
  hardware_interface::HardwareComponentParams params;
  params.hardware_info = hardware_info;
  params.clock = std::make_shared<rclcpp::Clock>();
  params.logger = rclcpp::get_logger("franka_hardware_test");

  InitializedHardwareSystem result;
  result.system = std::make_unique<hardware_interface::System>(std::move(driver));
  result.state = result.system->initialize(params);
  if (result.state.id() == lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED) {
    result.state_interfaces = result.system->export_state_interfaces();
    result.command_interfaces = result.system->export_command_interfaces();
    result.state = result.system->configure();
  }
  return result;
}

/**
 * Finds an exported state interface by its full `<prefix>/<interface>` name.
 *
 * @param states Exported state interfaces
 * @param name Full state interface name
 * @return hardware_interface::StateInterface::ConstSharedPtr Matching handle, or nullptr if absent
 */
inline auto findStateInterface(
    const std::vector<hardware_interface::StateInterface::ConstSharedPtr>& states,
    const std::string& name) -> hardware_interface::StateInterface::ConstSharedPtr {
  for (const auto& state : states) {
    if (state->get_name() == name) {
      return state;
    }
  }
  return nullptr;
}

/**
 * Writes `values` into the exported command interfaces matching `names` in order.
 *
 * @param interfaces Exported command interfaces
 * @param names Full `<prefix>/<interface>` command interface names
 * @param values Values to write into each matching handle
 */
inline auto setCommandValues(
    const std::vector<hardware_interface::CommandInterface::SharedPtr>& interfaces,
    const std::vector<std::string>& names,
    const std::vector<double>& values) -> void {
  ASSERT_EQ(names.size(), values.size());
  for (size_t i = 0; i < names.size(); ++i) {
    const std::string& interface_name = names.at(i);
    auto it = std::find_if(
        interfaces.begin(), interfaces.end(),
        [&interface_name](const auto& handle) { return handle->get_name() == interface_name; });
    ASSERT_NE(it, interfaces.end()) << "Missing: " << interface_name;
    ASSERT_TRUE((*it)->set_value(values.at(i)));
  }
}

/**
 * Gets the path to a directory the given file is in
 * @param path A file path
 * @return std::string The string ending at the last '/'
 */
inline auto getDirectoryName(const std::string& path) -> std::string {
  const size_t last_slash_idx = path.rfind('/');
  if (std::string::npos != last_slash_idx) {
    return path.substr(0, last_slash_idx + 1);
  }
  return "";
}

/**
 * Reads a file into a string
 * @param filename The name of the file to read
 * @return std::string The contents of the file
 */
inline auto readFileToString(const std::string& filename) -> std::string {
  auto file = std::ifstream(filename);
  if (!file.is_open()) {
    std::cerr << "Error opening file: " << filename << std::endl;
    return "";
  }

  auto oss = std::ostringstream();
  oss << file.rdbuf();
  file.close();

  return oss.str();
}

#define TEST_CASE_DIRECTORY getDirectoryName(__FILE__)
