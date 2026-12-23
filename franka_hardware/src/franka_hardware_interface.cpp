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

#include <fmt/core.h>
#include <fmt/format.h>
#include <algorithm>
#include <bit>
#include <cmath>
#include <exception>
#include <mutex>

#include <franka/exception.h>
#include <franka/logging/logger.hpp>
#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/introspection.hpp>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>

#include <rclcpp/macros.hpp>
#include <rclcpp/rclcpp.hpp>

#include "franka_hardware/franka_hardware_interface.hpp"
#include "franka_hardware/ros_libfranka_logger.hpp"

const std::string kVersionName = "version";
const std::string kRobotIpName = "robot_ip";
const std::string kArmIdName = "robot_type";

namespace {

auto parseVersion(const std::string& version_str) {
  std::vector<std::string> version_parts;
  std::stringstream ss(version_str);
  std::string item;
  while (std::getline(ss, item, '.')) {
    version_parts.push_back(item);
  }

  if (version_parts.size() != 3) {
    throw std::invalid_argument(
        "\033[1;31mInvalid version structure in URDF. Please update your URDF (aka "
        "franka_description).\033[0m");
  }

  return std::make_tuple(std::stoi(version_parts[0]), std::stoi(version_parts[1]),
                         std::stoi(version_parts[2]));
}

auto makeUnlistedInterface(const std::string& prefix,
                           const std::string& name,
                           const std::string& initial_value = "0")
    -> hardware_interface::InterfaceDescription {
  hardware_interface::InterfaceInfo info{};
  info.name = name;
  info.initial_value = initial_value;
  return hardware_interface::InterfaceDescription(prefix, info);
}

}  // namespace
namespace franka_hardware {

FrankaHardwareInterface::FrankaHardwareInterface(const std::shared_ptr<Robot>& robot,
                                                 const std::string& robot_type)
    : FrankaHardwareInterface() {
  robot_ = robot;  // NOLINT(cppcoreguidelines-prefer-member-initializer)
  robot_type_ = robot_type;
}

FrankaHardwareInterface::FrankaHardwareInterface()
    : command_interfaces_info_({
          {hardware_interface::HW_IF_EFFORT, kNumberOfJoints, effort_interface_claimed_},
          {hardware_interface::HW_IF_VELOCITY, kNumberOfJoints, velocity_joint_interface_claimed_},
          {hardware_interface::HW_IF_POSITION, kNumberOfJoints, position_joint_interface_claimed_},
          {k_HW_IF_ELBOW_COMMAND, hw_elbow_command_names_.size(), elbow_command_interface_claimed_},
          {k_HW_IF_CARTESIAN_VELOCITY, hw_cartesian_velocities_.size(),
           velocity_cartesian_interface_claimed_},
          {k_HW_IF_CARTESIAN_POSE_COMMAND, hw_cartesian_pose_commands_.size(),
           pose_cartesian_interface_claimed_},
      }) {
  // Allow libfranka to use the ROS logger
  franka::logging::addLogger(std::make_shared<RosLibfrankaLogger>(logger_));
}

void FrankaHardwareInterface::buildUnlistedStateInterfaces() {
  unlisted_state_interfaces_.clear();
  unlisted_state_interfaces_.reserve(3 + cartesian_pose_state_handles_.size() +
                                     elbow_state_handles_.size());

  unlisted_state_interfaces_.push_back(
      {makeUnlistedInterface(prefix_ + robot_type_, k_robot_state_interface_name),
       &robot_state_handle_});
  unlisted_state_interfaces_.push_back(
      {makeUnlistedInterface(prefix_ + robot_type_, k_robot_model_interface_name),
       &robot_model_handle_});

  for (size_t i = 0; i < cartesian_pose_state_handles_.size(); ++i) {
    // 4x4 column-major homogeneous identity matrix: 1 on diagonal indices (0, 5, 10, 15).
    const std::string initial_value = (i % 5 == 0) ? "1" : "0";
    unlisted_state_interfaces_.push_back(
        {makeUnlistedInterface(prefix_ + std::to_string(i), k_HW_IF_CARTESIAN_POSE_STATE,
                               initial_value),
         &cartesian_pose_state_handles_.at(i)});
  }

  for (size_t i = 0; i < elbow_state_names_.size(); ++i) {
    unlisted_state_interfaces_.push_back(
        {makeUnlistedInterface(prefix_ + elbow_state_names_.at(i), k_HW_IF_ELBOW_STATE),
         &elbow_state_handles_.at(i)});
  }

  unlisted_state_interfaces_.push_back(
      {makeUnlistedInterface(prefix_ + robot_type_, "robot_time"), &robot_time_handle_});
}

std::vector<hardware_interface::InterfaceDescription>
FrankaHardwareInterface::export_unlisted_state_interface_descriptions() {
  std::vector<hardware_interface::InterfaceDescription> descriptions;
  descriptions.reserve(unlisted_state_interfaces_.size());
  for (const auto& entry : unlisted_state_interfaces_) {
    descriptions.push_back(entry.description);
  }
  return descriptions;
}

CallbackReturn FrankaHardwareInterface::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  auto resolve_state_handle = [this](const std::string& name,
                                     hardware_interface::StateInterface::SharedPtr& out) -> bool {
    if (!has_state(name)) {
      RCLCPP_FATAL(logger_, "Expected state interface '%s' was not exported.", name.c_str());
      return false;
    }
    out = get_state_interface_handle(name);
    return true;
  };
  auto seed_zero_if_unset = [this](const hardware_interface::StateInterface::SharedPtr& handle) {
    double current = 0.0;
    if (!get_state(handle, current, true) || !std::isfinite(current)) {
      std::ignore = set_state(handle, 0.0, true);
    }
  };

  for (auto& push : joint_state_pushes_) {
    if (!resolve_state_handle(push.name, push.handle)) {
      return CallbackReturn::ERROR;
    }
    seed_zero_if_unset(push.handle);
  }

  for (const auto& entry : unlisted_state_interfaces_) {
    if (!resolve_state_handle(entry.description.get_name(), *entry.handle_slot)) {
      return CallbackReturn::ERROR;
    }
  }

  for (auto& sensor_state : force_torque_sensor_states_) {
    if (!resolve_state_handle(sensor_state.name, sensor_state.handle)) {
      return CallbackReturn::ERROR;
    }
    seed_zero_if_unset(sensor_state.handle);
  }

  for (auto& pull : command_pulls_) {
    if (!has_command(pull.name)) {
      RCLCPP_FATAL(logger_, "Expected command interface '%s' was not exported.", pull.name.c_str());
      return CallbackReturn::ERROR;
    }
    pull.handle = get_command_interface_handle(pull.name);
  }

  std::ignore = set_state(robot_state_handle_, std::bit_cast<double>(&robot_state_box_), true);
  std::ignore = seedCommandInterfaces(true);
  return CallbackReturn::SUCCESS;
}

CallbackReturn FrankaHardwareInterface::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  // Blocking lock, not read(): activation must gate on a fresh state, never a skipped cycle.
  {
    std::lock_guard<realtime_tools::prio_inherit_mutex> lock(control_mutex_);
    active_mode_ = ControlInterface::None;
    needs_initial_command_ = true;
    control_fault_latched_.store(false);
    hw_franka_model_ptr_ = nullptr;
    if (readHoldingControlMutex() != hardware_interface::return_type::OK) {
      return CallbackReturn::ERROR;
    }
  }

  // Defensive: read() returns OK when it latches a ControlException without refreshing state.
  // Refuse activation on that latch before inspecting the robot state box.
  if (control_fault_latched_.load()) {
    RCLCPP_ERROR(logger_,
                 "Cannot activate hardware while a control fault is latched. "
                 "Clear the robot error before activating the hardware.");
    return CallbackReturn::FAILURE;
  }

  // Refuse activation while the robot is still in reflex or reports active errors.
  const franka::RobotState robot_state = robot_state_box_.get();
  if (robot_state.robot_mode == franka::RobotMode::kReflex ||
      static_cast<bool>(robot_state.current_errors)) {
    const std::string error_detail =
        static_cast<bool>(robot_state.current_errors)
            ? (": " + static_cast<std::string>(robot_state.current_errors))
            : "";
    RCLCPP_ERROR(logger_,
                 "Cannot activate hardware while the robot is in reflex or has active errors%s. "
                 "Clear the robot error before activating the hardware.",
                 error_detail.c_str());
    return CallbackReturn::FAILURE;
  }
  std::ignore = seedCommandInterfaces(true);
  return CallbackReturn::SUCCESS;
}

bool FrankaHardwareInterface::seedCommandInterfaces(bool wait_until_set,
                                                    const std::vector<double>* target_filter) {
  bool all_set = true;
  for (const auto& pull : command_pulls_) {
    if (target_filter != nullptr && pull.target != target_filter) {
      continue;
    }
    all_set = set_command(pull.handle, (*pull.target)[pull.index], wait_until_set) && all_set;
  }
  return all_set;
}

FrankaHardwareInterface::~FrankaHardwareInterface() {
  // Ensure executor is fully stopped and nodes are removed before members are destroyed.
  // This prevents races where executor worker threads are still running callbacks
  // that reference nodes or robot_ during destruction.
  if (executor_) {
    if (action_node_) {
      executor_->remove_node(action_node_);
    }
    if (service_node_) {
      executor_->remove_node(service_node_);
    }
    executor_.reset();
  }
  action_node_.reset();
  service_node_.reset();
}

CallbackReturn FrankaHardwareInterface::on_deactivate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  std::lock_guard<realtime_tools::prio_inherit_mutex> lock(control_mutex_);

  robot_->stopRobot();

  active_mode_ = ControlInterface::None;
  needs_initial_command_ = true;
  control_fault_latched_.store(false);
  return CallbackReturn::SUCCESS;
}

CallbackReturn FrankaHardwareInterface::on_shutdown(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  // The controller_manager's pal_statistics publisher threads outlive the ROS context on SIGINT,
  // causing "context cannot be slept with because it's invalid!" errors. This callback runs
  // inside the pre-shutdown sequence (context still valid), so the publisher threads are joined
  // here. The registries themselves must stay alive: the controller_manager's update thread keeps
  // publishing into them until the context is invalidated, and pal_statistics' registry map is
  // not thread-safe, so deleting them here crashes ros2_control_node.
  STOP_PUBLISHER_THREAD(hardware_interface::DEFAULT_REGISTRY_KEY);
  STOP_PUBLISHER_THREAD(hardware_interface::CM_STATISTICS_KEY);
  return CallbackReturn::SUCCESS;
}

void FrankaHardwareInterface::initializePositionCommands(const franka::RobotState& robot_state) {
  if (!needs_initial_command_ || active_mode_ == ControlInterface::None) {
    return;
  }

  bool seeded = true;
  switch (active_mode_) {
    case ControlInterface::JointPosition:
      std::copy(robot_state.q.begin(), robot_state.q.end(), hw_position_commands_.begin());
      seeded = seedCommandInterfaces(false, &hw_position_commands_);
      break;
    case ControlInterface::CartesianPose:
      std::copy(robot_state.O_T_EE.begin(), robot_state.O_T_EE.end(),
                hw_cartesian_pose_commands_.begin());
      seeded = seedCommandInterfaces(false, &hw_cartesian_pose_commands_);
      break;
    case ControlInterface::CartesianPoseWithElbow:
      std::copy(robot_state.O_T_EE.begin(), robot_state.O_T_EE.end(),
                hw_cartesian_pose_commands_.begin());
      std::copy(robot_state.elbow.begin(), robot_state.elbow.end(), hw_elbow_command_.begin());
      seeded = seedCommandInterfaces(false, &hw_cartesian_pose_commands_) &&
               seedCommandInterfaces(false, &hw_elbow_command_);
      break;
    case ControlInterface::CartesianVelocityWithElbow:
      std::copy(robot_state.elbow.begin(), robot_state.elbow.end(), hw_elbow_command_.begin());
      seeded = seedCommandInterfaces(false, &hw_elbow_command_);
      break;
    default:
      break;
  }

  if (seeded) {
    needs_initial_command_ = false;
  }
}

void FrankaHardwareInterface::updateStateInterfaces(const franka::RobotState& robot_state) {
  // robot state topic is reliable, this set is blocking!
  robot_state_box_.set(robot_state);

  auto push_state = [this](const hardware_interface::StateInterface::SharedPtr& handle,
                           double value) {
    if (!set_state(handle, value, false)) {
      RCLCPP_DEBUG(logger_, "read(): state interface '%s' handle lock contended",
                   handle->get_name().c_str());
    }
  };

  for (const auto& push : joint_state_pushes_) {
    push_state(push.handle, (robot_state.*push.source).at(push.index));
  }

  // The pointer to hw_franka_model_ptr_ is smuggled through a StateInterface as the bit pattern of
  // a double, decoded by franka_semantic_components (&robot_state_box_ never changes and is seeded
  // once in on_configure()).
  push_state(robot_model_handle_, std::bit_cast<double>(hw_franka_model_ptr_));

  for (auto i = 0U; i < cartesian_pose_state_handles_.size(); i++) {
    push_state(cartesian_pose_state_handles_.at(i), robot_state.O_T_EE.at(i));
  }
  for (auto i = 0U; i < elbow_state_handles_.size(); i++) {
    push_state(elbow_state_handles_.at(i), robot_state.elbow.at(i));
  }
  for (const auto& sensor_state : force_torque_sensor_states_) {
    push_state(sensor_state.handle, robot_state.K_F_ext_hat_K.at(sensor_state.index));
  }

  push_state(robot_time_handle_, robot_state.time.toSec());
}

hardware_interface::return_type FrankaHardwareInterface::read(const rclcpp::Time& /*time*/,
                                                              const rclcpp::Duration& /*period*/) {
  if (control_fault_latched_.load()) {
    // Preserve the last captured state while the control fault remains latched.
    return hardware_interface::return_type::OK;
  }
  // Skip, don't block: mode switches and on_deactivate() hold control_mutex_ for tens of ms.
  std::unique_lock<realtime_tools::prio_inherit_mutex> lock(control_mutex_, std::try_to_lock);
  if (!lock.owns_lock()) {
    RCLCPP_DEBUG(logger_, "read() skipped: a command mode switch or deactivation");
    return hardware_interface::return_type::OK;
  }
  return readHoldingControlMutex();
}

hardware_interface::return_type FrankaHardwareInterface::readHoldingControlMutex() {
  if (hw_franka_model_ptr_ == nullptr) {
    hw_franka_model_ptr_ = robot_->getModel();
  }

  franka::RobotState robot_state;
  try {
    robot_state = robot_->readOnce();
  } catch (const franka::ControlException& e) {
    if (!control_fault_latched_.exchange(true)) {
      RCLCPP_ERROR(logger_, "%s Clear the robot error before activating the hardware.", e.what());
    }
    return hardware_interface::return_type::OK;
  } catch (const franka::NetworkException& e) {
    RCLCPP_ERROR(logger_, "%s", e.what());
    return hardware_interface::return_type::ERROR;
  }

  updateStateInterfaces(robot_state);
  initializePositionCommands(robot_state);
  stale_after_switch_ = false;

  return hardware_interface::return_type::OK;
}

template <typename CommandType>
bool hasInfinite(const CommandType& commands) {
  return std::any_of(commands.begin(), commands.end(),
                     [](double command) { return !std::isfinite(command); });
}

hardware_interface::return_type FrankaHardwareInterface::write(const rclcpp::Time& /*time*/,
                                                               const rclcpp::Duration& /*period*/) {
  if (control_fault_latched_.load()) {
    return hardware_interface::return_type::DEACTIVATE;
  }

  std::unique_lock<realtime_tools::prio_inherit_mutex> lock(control_mutex_, std::try_to_lock);
  if (!lock.owns_lock()) {
    for (const auto& pull : command_pulls_) {
      double value{};
      if (get_command(pull.handle, value, false) && !std::isfinite(value)) {
        RCLCPP_ERROR(logger_, "Rejecting non-finite command values.");
        return hardware_interface::return_type::ERROR;
      }
    }
    RCLCPP_DEBUG(logger_, "write() skipped: a command mode switch or deactivation");
    return hardware_interface::return_type::OK;
  }

  for (auto& pull : command_pulls_) {
    if (!get_command(pull.handle, pull.pulled_value, false)) {
      RCLCPP_DEBUG(logger_, "write() skipped: command interface '%s' handle lock contended",
                   pull.name.c_str());
      return hardware_interface::return_type::OK;
    }
  }
  if (std::any_of(command_pulls_.begin(), command_pulls_.end(),
                  [](const auto& pull) { return !std::isfinite(pull.pulled_value); }) ||
      hasInfinite(hw_position_commands_) || hasInfinite(hw_effort_commands_) ||
      hasInfinite(hw_velocity_commands_) || hasInfinite(hw_cartesian_velocities_) ||
      hasInfinite(hw_elbow_command_) || hasInfinite(hw_cartesian_pose_commands_)) {
    RCLCPP_ERROR(logger_, "Rejecting non-finite command values.");
    return hardware_interface::return_type::ERROR;
  }

  // Skip write() until a fresh read() follows the switch.
  if (stale_after_switch_) {
    RCLCPP_DEBUG(logger_, "write() skipped: command mode switched since the last read()");
    return hardware_interface::return_type::OK;
  }

  if (needs_initial_command_) {
    return hardware_interface::return_type::OK;
  }

  for (const auto& pull : command_pulls_) {
    (*pull.target)[pull.index] = pull.pulled_value;
  }

  try {
    switch (active_mode_) {
      case ControlInterface::Effort:
        robot_->writeOnce(hw_effort_commands_);
        break;
      case ControlInterface::JointVelocity:
        robot_->writeOnce(hw_velocity_commands_);
        break;
      case ControlInterface::JointPosition:
        robot_->writeOnce(hw_position_commands_);
        break;
      case ControlInterface::CartesianVelocity:
        robot_->writeOnce(hw_cartesian_velocities_);
        break;
      case ControlInterface::CartesianVelocityWithElbow:
        robot_->writeOnce(hw_cartesian_velocities_, hw_elbow_command_);
        break;
      case ControlInterface::CartesianPose:
        robot_->writeOnce(hw_cartesian_pose_commands_);
        break;
      case ControlInterface::CartesianPoseWithElbow:
        robot_->writeOnce(hw_cartesian_pose_commands_, hw_elbow_command_);
        break;
      case ControlInterface::None:
        break;
    }
  } catch (const franka::ControlException& e) {
    if (!control_fault_latched_.exchange(true)) {
      RCLCPP_ERROR(logger_, "%s Clear the robot error before activating the hardware.", e.what());
    }
    return hardware_interface::return_type::DEACTIVATE;
  } catch (const franka::NetworkException& e) {
    RCLCPP_ERROR(logger_, "%s", e.what());
    return hardware_interface::return_type::ERROR;
  } catch (const franka::Exception& e) {
    RCLCPP_ERROR(logger_, "Write failed: %s", e.what());
    return hardware_interface::return_type::ERROR;
  } catch (const std::runtime_error& e) {
    // active_mode_ disagrees with libfranka's control: a real fault, never a switch race.
    RCLCPP_ERROR(logger_, "Write failed, no control interface active: %s", e.what());
    return hardware_interface::return_type::ERROR;
  }

  return hardware_interface::return_type::OK;
}

bool FrankaHardwareInterface::parseJointInterfaces() {
  if (info_.joints.size() > kNumberOfJoints) {
    RCLCPP_FATAL(logger_, "Got %zu joints. Expected at most %zu.", info_.joints.size(),
                 kNumberOfJoints);
    return false;
  }

  joint_state_pushes_.clear();
  for (size_t joint_index = 0; joint_index < info_.joints.size(); ++joint_index) {
    const auto& joint = info_.joints[joint_index];
    for (const auto& state_interface : joint.state_interfaces) {
      const std::array<double, kNumberOfJoints> franka::RobotState::*source = nullptr;
      if (state_interface.name == hardware_interface::HW_IF_POSITION) {
        source = &franka::RobotState::q;
      } else if (state_interface.name == hardware_interface::HW_IF_VELOCITY) {
        source = &franka::RobotState::dq;
      } else if (state_interface.name == hardware_interface::HW_IF_EFFORT) {
        source = &franka::RobotState::tau_J;
      } else {
        RCLCPP_FATAL(logger_, "Joint '%s' declares unsupported state interface '%s'.",
                     joint.name.c_str(), state_interface.name.c_str());
        return false;
      }
      joint_state_pushes_.push_back(
          {joint.name + "/" + state_interface.name, nullptr, source, joint_index});
    }
    for (const auto& command_interface : joint.command_interfaces) {
      auto map_it = command_interface_map_.find(command_interface.name);
      if (map_it == command_interface_map_.end() || joint_index >= map_it->second.size()) {
        RCLCPP_FATAL(logger_, "Joint '%s' declares unsupported command interface '%s'.",
                     joint.name.c_str(), command_interface.name.c_str());
        return false;
      }
      std::string full_name = joint.name + "/" + command_interface.name;
      exported_command_interfaces_.insert(full_name);
      command_pulls_.push_back({std::move(full_name), nullptr, &map_it->second, joint_index});
    }
  }
  return true;
}

bool FrankaHardwareInterface::parseGpioCommandInterfaces() {
  for (const auto& gpio : info_.gpios) {
    for (const auto& command_interface : gpio.command_interfaces) {
      auto map_it = command_interface_map_.find(command_interface.name);
      if (map_it == command_interface_map_.end()) {
        RCLCPP_FATAL(logger_, "GPIO '%s' declares unsupported command interface '%s'.",
                     gpio.name.c_str(), command_interface.name.c_str());
        return false;
      }
      size_t vector_index = 0;
      try {
        vector_index = std::stoul(gpio.parameters.at("index"));
      } catch (const std::exception& ex) {
        RCLCPP_FATAL(logger_, "GPIO '%s' has missing or invalid 'index' parameter: %s",
                     gpio.name.c_str(), ex.what());
        return false;
      }
      if (vector_index >= map_it->second.size()) {
        RCLCPP_FATAL(
            logger_, "GPIO '%s' index %zu is out of range for command interface '%s' (size %zu).",
            gpio.name.c_str(), vector_index, command_interface.name.c_str(), map_it->second.size());
        return false;
      }
      std::string full_name = gpio.name + "/" + command_interface.name;
      exported_command_interfaces_.insert(full_name);
      command_pulls_.push_back({std::move(full_name), nullptr, &map_it->second, vector_index});
    }
  }
  return true;
}

bool FrankaHardwareInterface::parseSensorInterfaces() {
  force_torque_sensor_states_.clear();
  for (const auto& sensor : info_.sensors) {
    if (sensor.state_interfaces.size() > kForceTorqueSensorSize) {
      RCLCPP_FATAL(logger_, "Sensor '%s' declares %zu state interfaces (max %zu).",
                   sensor.name.c_str(), sensor.state_interfaces.size(), kForceTorqueSensorSize);
      return false;
    }
    for (size_t i = 0; i < sensor.state_interfaces.size(); i++) {
      force_torque_sensor_states_.push_back(
          {sensor.name + "/" + sensor.state_interfaces[i].name, nullptr, i});
    }
  }
  return true;
}

CallbackReturn FrankaHardwareInterface::on_init(const hardware_interface::HardwareInfo& info) {
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  try {
    auto version_str = info_.hardware_parameters.at(kVersionName);
    auto [major, minor, patch] = parseVersion(version_str);

    RCLCPP_INFO(logger_, "Parsed Franka ros2_control interface version: %d.%d.%d", major, minor,
                patch);

    if (kSupportedControlInterfaceMajor != major) {
      RCLCPP_FATAL(logger_,
                   "Unsupported major version of the Franka ros2_control interface. Expected "
                   "major version %d, got %d. Please update your URDF (aka franka_description).",
                   kSupportedControlInterfaceMajor, major);
      return CallbackReturn::ERROR;
    }
  } catch (const std::out_of_range& ex) {
    std::cout << "Parameter 'version' is not set. Please update your URDF (aka franka_description)."
              << std::endl;
    RCLCPP_FATAL(logger_,
                 "Parameter '%s' is not set. Please update your URDF (aka franka_description).",
                 kVersionName.c_str());
    return CallbackReturn::ERROR;
  }

  try {
    robot_ip_ = info_.hardware_parameters.at(kRobotIpName);
  } catch (const std::out_of_range& ex) {
    RCLCPP_FATAL(logger_, "Parameter '%s' is not set", kRobotIpName.c_str());
    return CallbackReturn::ERROR;
  }

  try {
    robot_type_ = info_.hardware_parameters.at(kArmIdName);
  } catch (const std::out_of_range& ex) {
    RCLCPP_WARN(logger_, "Parameter '%s' is not set.", kArmIdName.c_str());
    RCLCPP_WARN(logger_,
                "Deprecation Warning: In the next release, 'robot_type' should be set in the URDF. "
                "Using 'panda' as default 'robot_type' will not be supported."
                "Please use the latest franka_description package from: "
                "https://github.com/frankarobotics/franka_description");
  }

  try {
    prefix_ = info_.hardware_parameters.at("prefix");
  } catch (const std::out_of_range& ex) {
    RCLCPP_INFO(logger_, "Parameter 'prefix' is not set. Using empty prefix.");
    prefix_ = "";
  }

  command_pulls_.clear();
  exported_command_interfaces_.clear();
  if (!parseJointInterfaces() || !parseGpioCommandInterfaces() || !parseSensorInterfaces()) {
    return CallbackReturn::ERROR;
  }
  buildUnlistedStateInterfaces();

  if (!robot_) {
    try {
      RCLCPP_INFO(logger_, "Connecting to robot at \"%s\" ...", robot_ip_.c_str());
      robot_ = std::make_shared<Robot>(robot_ip_, logger_);
    } catch (const franka::Exception& e) {
      RCLCPP_FATAL(logger_, "Could not connect to robot");
      RCLCPP_FATAL(logger_, "%s", fmt::format("{}", e.what()).c_str());
      return CallbackReturn::ERROR;
    }
    RCLCPP_INFO(logger_, "Successfully connected to robot");
  }

  service_node_ =
      std::make_shared<FrankaParamServiceServer>(rclcpp::NodeOptions(), robot_, prefix_);
  executor_ = std::make_shared<FrankaExecutor>();
  executor_->add_node(service_node_);

  action_node_ = std::make_shared<ActionServer>(rclcpp::NodeOptions(), robot_, prefix_);
  executor_->add_node(action_node_);

  return CallbackReturn::SUCCESS;
}

ControlInterface FrankaHardwareInterface::getActiveMode() const {
  return active_mode_;
}

hardware_interface::return_type FrankaHardwareInterface::perform_command_mode_switch(
    const std::vector<std::string>& start_interfaces,
    const std::vector<std::string>& stop_interfaces) {
  // Held across the blocking libfranka calls on purpose: a concurrent readOnce() races
  // stopRobot(). Do not release it; read() and write() skip instead.
  std::lock_guard<realtime_tools::prio_inherit_mutex> lock(control_mutex_);

  auto swap_claims = [this](std::vector<bool>& claims) {
    for (size_t i = 0; i < claims.size(); ++i) {
      const bool claim = claims[i];
      claims[i] = command_interfaces_info_[i].claim_flag;
      command_interfaces_info_[i].claim_flag = claim;
    }
  };
  auto claims = claimsAfterSwitch(start_interfaces, stop_interfaces);
  swap_claims(claims);
  // A switch that fails must leave the claims as they were: its controllers are not started
  try {
    const auto result = startClaimedMode();
    if (result != hardware_interface::return_type::OK) {
      swap_claims(claims);
    }
    return result;
  } catch (...) {
    swap_claims(claims);
    throw;
  }
}

hardware_interface::return_type FrankaHardwareInterface::startClaimedMode() {
  if (elbow_command_interface_claimed_ &&
      !(velocity_cartesian_interface_claimed_ || pose_cartesian_interface_claimed_)) {
    RCLCPP_FATAL(logger_, "Elbow cannot be commanded without cartesian velocity or pose interface");
    return hardware_interface::return_type::ERROR;
  }

  ControlInterface desired = ControlInterface::None;

  if (effort_interface_claimed_) {
    desired = ControlInterface::Effort;
  } else if (velocity_joint_interface_claimed_) {
    desired = ControlInterface::JointVelocity;
  } else if (position_joint_interface_claimed_) {
    desired = ControlInterface::JointPosition;
  } else if (pose_cartesian_interface_claimed_ && elbow_command_interface_claimed_) {
    desired = ControlInterface::CartesianPoseWithElbow;
  } else if (pose_cartesian_interface_claimed_) {
    desired = ControlInterface::CartesianPose;
  } else if (velocity_cartesian_interface_claimed_ && elbow_command_interface_claimed_) {
    desired = ControlInterface::CartesianVelocityWithElbow;
  } else if (velocity_cartesian_interface_claimed_) {
    desired = ControlInterface::CartesianVelocity;
  }

  if (desired == active_mode_) {
    return hardware_interface::return_type::OK;
  }

  // None first: a throw below must never leave a mode pointing at a torn-down control.
  active_mode_ = ControlInterface::None;
  stale_after_switch_ = true;
  needs_initial_command_ = true;
  robot_->stopRobot();

  switch (desired) {
    case ControlInterface::Effort:
      std::fill(hw_effort_commands_.begin(), hw_effort_commands_.end(), 0);
      robot_->initializeTorqueInterface();
      needs_initial_command_ = false;
      break;
    case ControlInterface::JointVelocity:
      std::fill(hw_velocity_commands_.begin(), hw_velocity_commands_.end(), 0);
      robot_->initializeJointVelocityInterface();
      needs_initial_command_ = false;
      break;
    case ControlInterface::JointPosition:
      robot_->initializeJointPositionInterface();
      needs_initial_command_ = true;
      break;
    case ControlInterface::CartesianVelocity:
      std::fill(hw_cartesian_velocities_.begin(), hw_cartesian_velocities_.end(), 0);
      robot_->initializeCartesianVelocityInterface();
      needs_initial_command_ = false;
      break;
    case ControlInterface::CartesianVelocityWithElbow:
      std::fill(hw_cartesian_velocities_.begin(), hw_cartesian_velocities_.end(), 0);
      robot_->initializeCartesianVelocityInterface();
      needs_initial_command_ = true;
      break;
    case ControlInterface::CartesianPose:
      robot_->initializeCartesianPoseInterface();
      needs_initial_command_ = true;
      break;
    case ControlInterface::CartesianPoseWithElbow:
      robot_->initializeCartesianPoseInterface();
      needs_initial_command_ = true;
      break;
    case ControlInterface::None:
      needs_initial_command_ = true;
      break;
  }

  active_mode_ = desired;
  std::ignore = seedCommandInterfaces(true);
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type FrankaHardwareInterface::prepare_command_mode_switch(
    const std::vector<std::string>& start_interfaces,
    const std::vector<std::string>& stop_interfaces) {
  // Check if the number of start and stop interfaces is valid
  if (start_interfaces.size() == max_number_start_interfaces) {
    RCLCPP_FATAL(logger_,
                 "Invalid number of start interface. Do you return empty array in your controllers "
                 "command_interface_configuration?");
    return hardware_interface::return_type::ERROR;
  }

  // Only a check: the claims change in perform_command_mode_switch(), once the switch is made
  std::ignore = claimsAfterSwitch(start_interfaces, stop_interfaces);
  return hardware_interface::return_type::OK;
}

std::vector<bool> FrankaHardwareInterface::claimsAfterSwitch(
    const std::vector<std::string>& start_interfaces,
    const std::vector<std::string>& stop_interfaces) const {
  auto contains_interface_type = [this](const std::string& interface,
                                        const std::string& interface_type) {
    // Check if we export this exact interface AND it matches the requested type
    if (exported_command_interfaces_.count(interface) > 0) {
      // Verify the interface type matches
      size_t slash_pos = interface.find('/');
      if (slash_pos != std::string::npos && slash_pos + 1 < interface.size()) {
        std::string actual_type = interface.substr(slash_pos + 1);
        return actual_type == interface_type;
      }
    }
    return false;
  };

  auto generate_error_message = [this](const std::string& start_stop_command,
                                       const std::string& interface_name,
                                       size_t actual_interface_size,
                                       size_t expected_interface_size) {
    std::string error_message =
        fmt::format("Invalid number of {} interfaces to {}. Expected {}, given {}", interface_name,
                    start_stop_command, expected_interface_size, actual_interface_size);
    RCLCPP_FATAL(logger_, "%s", error_message.c_str());

    throw std::invalid_argument(error_message);
  };

  std::vector<bool> claims;
  for (const auto& interface : command_interfaces_info_) {
    bool claim = interface.claim_flag;
    size_t num_stop_interface =
        std::count_if(stop_interfaces.begin(), stop_interfaces.end(),
                      [contains_interface_type, &interface](const std::string& interface_given) {
                        return contains_interface_type(interface_given, interface.interface_type);
                      });
    size_t num_start_interface =
        std::count_if(start_interfaces.begin(), start_interfaces.end(),
                      [contains_interface_type, &interface](const std::string& interface_given) {
                        return contains_interface_type(interface_given, interface.interface_type);
                      });

    if (num_stop_interface == interface.size) {
      claim = false;
    } else if (num_stop_interface != 0U) {
      generate_error_message("stop", interface.interface_type, num_stop_interface, interface.size);
    }
    if (num_start_interface == interface.size) {
      claim = true;
    } else if (num_start_interface != 0U) {
      generate_error_message("start", interface.interface_type, num_start_interface,
                             interface.size);
    }
    claims.push_back(claim);
  }

  return claims;
}
}  // namespace franka_hardware

#include "pluginlib/class_list_macros.hpp"
// NOLINTNEXTLINE
PLUGINLIB_EXPORT_CLASS(franka_hardware::FrankaHardwareInterface,
                       hardware_interface::SystemInterface)
