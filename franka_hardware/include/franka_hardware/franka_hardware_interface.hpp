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

#include <array>
#include <atomic>
#include <map>
#include <memory>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include <realtime_tools/mutex.hpp>
#include <realtime_tools/realtime_thread_safe_box.hpp>

#include <hardware_interface/handle.hpp>
#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include "franka_action_server.hpp"
#include "franka_hardware/franka_executor.hpp"
#include "franka_hardware/franka_param_service_server.hpp"
#include "franka_hardware/robot.hpp"

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace franka_hardware {

enum class ControlInterface {
  None,
  Effort,
  JointVelocity,
  JointPosition,
  CartesianVelocity,
  CartesianVelocityWithElbow,
  CartesianPose,
  CartesianPoseWithElbow
};

class FrankaHardwareInterface : public hardware_interface::SystemInterface {
 public:
  explicit FrankaHardwareInterface(const std::shared_ptr<Robot>& robot,
                                   const std::string& robot_type);
  FrankaHardwareInterface();
  FrankaHardwareInterface(const FrankaHardwareInterface&) = delete;
  FrankaHardwareInterface& operator=(const FrankaHardwareInterface& other) = delete;
  FrankaHardwareInterface& operator=(FrankaHardwareInterface&& other) = delete;
  FrankaHardwareInterface(FrankaHardwareInterface&& other) = delete;
  ~FrankaHardwareInterface() override;

  hardware_interface::return_type prepare_command_mode_switch(
      const std::vector<std::string>& start_interfaces,
      const std::vector<std::string>& stop_interfaces) override;
  hardware_interface::return_type perform_command_mode_switch(
      const std::vector<std::string>& start_interfaces,
      const std::vector<std::string>& stop_interfaces) override;
  // Joint and gpio state/command interfaces, and the force/torque sensor, are declared in the
  // URDF and already picked up by the default on_export_state_interfaces()/
  // on_export_command_interfaces(); only robot_state/robot_model/robot_time, cartesian_pose_state
  // and elbow_state aren't tied to a joint/gpio/sensor and need explicit declaration here.
  std::vector<hardware_interface::InterfaceDescription>
  export_unlisted_state_interface_descriptions() override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State& previous_state) override;
  hardware_interface::return_type read(const rclcpp::Time& time,
                                       const rclcpp::Duration& period) override;
  hardware_interface::return_type write(const rclcpp::Time& time,
                                        const rclcpp::Duration& period) override;
  CallbackReturn on_init(const hardware_interface::HardwareInfo& info) override;
  static const size_t kNumberOfJoints = 7;

 protected:
  /**
   * @return ControlInterface The active command mode. Not thread-safe: call it only from the
   *   thread running read(), write() or perform_command_mode_switch(), never concurrently.
   */
  ControlInterface getActiveMode() const;

 private:
  struct InterfaceInfo {
    std::string interface_type;
    size_t size;
    bool& claim_flag;
  };

  static constexpr size_t kCartesianPoseSize = 16;
  static constexpr size_t kForceTorqueSensorSize = 6;

  void initializePositionCommands(const franka::RobotState& robot_state);
  void updateStateInterfaces(const franka::RobotState& robot_state);
  /**
   * Keeps every exported command interface (or only those targeting `target_filter`) populated with
   * a finite value matching the current command buffers (`hw_effort_commands_`,
   * `hw_cartesian_pose_commands_`, ...), so an interface no controller has written yet never reads
   * back `hardware_interface::Handle`'s NaN default.
   *
   * @param wait_until_set True to block until each handle lock is acquired, false to try-lock
   * @param target_filter Optional command buffer to restrict seeding to; nullptr seeds all
   * @return bool True if every selected command interface handle accepted its value
   */
  bool seedCommandInterfaces(bool wait_until_set,
                             const std::vector<double>* target_filter = nullptr);
  /**
   * Parses joint state and command interfaces from `info_.joints` into `joint_state_pushes_`,
   * `exported_command_interfaces_`, and `command_pulls_`.
   *
   * @return bool False if a joint count, interface name, or command interface index is invalid
   */
  bool parseJointInterfaces();
  /**
   * Parses GPIO command interfaces from `info_.gpios` into `exported_command_interfaces_` and
   * `command_pulls_`.
   *
   * @return bool False if a GPIO declares an unsupported command interface or an out-of-bounds
   *   index
   */
  bool parseGpioCommandInterfaces();
  /**
   * Parses force/torque sensor state interfaces from `info_.sensors` into
   * `force_torque_sensor_states_`.
   *
   * @return bool False if a sensor declares more state interfaces than `kForceTorqueSensorSize`
   */
  bool parseSensorInterfaces();
  /**
   * Populates `unlisted_state_interfaces_` with the descriptions and target handle slots for
   * `robot_state`, `robot_model`, `cartesian_pose_state`, `elbow_state`, and `robot_time`.
   */
  void buildUnlistedStateInterfaces();
  hardware_interface::return_type readHoldingControlMutex();

  /**
   * @brief Work out which interface types are claimed once a mode switch is through
   * @return std::vector<bool> The claims, in the order of command_interfaces_info_
   * @throws std::invalid_argument if only a part of an interface type is started or stopped
   */
  std::vector<bool> claimsAfterSwitch(const std::vector<std::string>& start_interfaces,
                                      const std::vector<std::string>& stop_interfaces) const;

  /**
   * @brief Start the control mode the claims ask for. The caller holds control_mutex_
   */
  hardware_interface::return_type startClaimedMode();

  // Support Franka ros2 control interface version
  const int kSupportedControlInterfaceMajor = 1;

  ControlInterface active_mode_{ControlInterface::None};
  bool needs_initial_command_{true};
  std::atomic<bool> control_fault_latched_{false};

  std::shared_ptr<Robot> robot_;
  std::shared_ptr<FrankaParamServiceServer> service_node_;
  std::shared_ptr<ActionServer> action_node_;
  std::shared_ptr<FrankaExecutor> executor_;

  // Torque joint commands for the effort command interface
  std::vector<double> hw_effort_commands_{0, 0, 0, 0, 0, 0, 0};
  // Position joint commands for the position command interface
  std::vector<double> hw_position_commands_{0, 0, 0, 0, 0, 0, 0};
  // Velocity joint commands for the position command interface
  std::vector<double> hw_velocity_commands_{0, 0, 0, 0, 0, 0, 0};

  /**
   * Desired Cartesian velocity with respect to the o-frame
   * "base frame O" with (vx, vy, vz)\ in [m/s] and
   * (wx, wy, wz) in [rad/s].
   */
  const std::string k_HW_IF_CARTESIAN_VELOCITY = "cartesian_velocity";
  std::vector<double> hw_cartesian_velocities_{0, 0, 0, 0, 0, 0};

  // Pose is represented as a column-major homogeneous transformation matrix.
  const std::string k_HW_IF_CARTESIAN_POSE_COMMAND = "cartesian_pose_command";
  std::vector<double> hw_cartesian_pose_commands_{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};

  /**
   * Elbow configuration.
   *
   * The values of the array are:
   *  - elbow[0]: Position of the 3rd joint in \f$[rad]\f$.
   *  - elbow[1]: Flip direction of the elbow (4th joint):
   *    - +1 if \f$q_4 > \alpha\f$
   *    - 0 if \f$q_4 == \alpha \f$
   *    - -1 if \f$q_4 < \alpha \f$
   *    .
   *    with \f$\alpha = -0.467002423653011\f$ \f$rad\f$
   */
  const std::string k_HW_IF_ELBOW_COMMAND = "elbow_command";
  std::vector<double> hw_elbow_command_{0, 0};

  std::map<std::string, std::vector<double>&> command_interface_map_{
      {hardware_interface::HW_IF_EFFORT, hw_effort_commands_},
      {hardware_interface::HW_IF_POSITION, hw_position_commands_},
      {hardware_interface::HW_IF_VELOCITY, hw_velocity_commands_},
      {k_HW_IF_CARTESIAN_VELOCITY, hw_cartesian_velocities_},
      {k_HW_IF_CARTESIAN_POSE_COMMAND, hw_cartesian_pose_commands_},
      {k_HW_IF_ELBOW_COMMAND, hw_elbow_command_}};

  std::array<std::string, 2> hw_elbow_command_names_{"joint_3_position", "joint_4_sign"};

  std::array<std::string, 2> elbow_state_names_{"joint_3_position", "joint_4_sign"};

  const std::string k_HW_IF_ELBOW_STATE = "elbow_state";
  const std::string k_HW_IF_CARTESIAN_POSE_STATE = "cartesian_pose_state";

  const std::vector<InterfaceInfo> command_interfaces_info_;

  // Latest RobotState for controllers/broadcasters. set from read(); consumers
  // copy under the box mutex via try_get()/get() — safe for multiple readers.
  realtime_tools::RealtimeThreadSafeBox<franka::RobotState> robot_state_box_;
  Model* hw_franka_model_ptr_ = nullptr;

  bool effort_interface_claimed_ = false;
  bool velocity_joint_interface_claimed_ = false;
  bool position_joint_interface_claimed_ = false;
  bool velocity_cartesian_interface_claimed_ = false;
  bool pose_cartesian_interface_claimed_ = false;
  bool elbow_command_interface_claimed_ = false;

  // Cached: constructing a logger allocates, and read()/write() log on the real-time path.
  rclcpp::Logger logger_{rclcpp::get_logger("FrankaHardwareInterface")};

  // Guarded by control_mutex_. Skips write() until a fresh read() follows the switch; async
  // controllers may still send one command computed from the pre-switch sample.
  bool stale_after_switch_{false};

  std::string robot_ip_;
  std::string robot_type_{"fr3"};
  std::string prefix_;  // Prefix for joint names in dual-arm setups (e.g.,
                        // "left_", "right_")
  const std::string k_robot_state_interface_name{"robot_state"};
  const std::string k_robot_model_interface_name{"robot_model"};
  const size_t max_number_start_interfaces = 45;
  realtime_tools::prio_inherit_mutex control_mutex_;

  std::unordered_set<std::string> exported_command_interfaces_;

  // Full interface names built in on_init() and resolved to shared-pointer handles in
  // on_configure() so read()/write() use non-waiting handle overloads without per-cycle string
  // lookup or blocking lock acquisition.
  struct JointStatePush {
    std::string name;
    hardware_interface::StateInterface::SharedPtr handle;
    const std::array<double, kNumberOfJoints> franka::RobotState::*source;
    size_t index;
  };
  std::vector<JointStatePush> joint_state_pushes_;

  // A command interface declared for a joint or gpio, together with its resolved handle and the
  // shared command vector slot (from command_interface_map_) its pulled value gets written into.
  struct CommandPull {
    std::string name;
    hardware_interface::CommandInterface::SharedPtr handle;
    std::vector<double>* target;
    size_t index;
    double pulled_value{0.0};
  };
  std::vector<CommandPull> command_pulls_;

  // Single source of truth for state interfaces not tied to a URDF joint/gpio/sensor: pairs each
  // exported InterfaceDescription with the handle slot populated in on_configure().
  struct UnlistedStateInterface {
    hardware_interface::InterfaceDescription description;
    hardware_interface::StateInterface::SharedPtr* handle_slot;
  };
  std::vector<UnlistedStateInterface> unlisted_state_interfaces_;

  hardware_interface::StateInterface::SharedPtr robot_state_handle_;
  hardware_interface::StateInterface::SharedPtr robot_model_handle_;
  hardware_interface::StateInterface::SharedPtr robot_time_handle_;
  std::array<hardware_interface::StateInterface::SharedPtr, kCartesianPoseSize>
      cartesian_pose_state_handles_;
  std::array<hardware_interface::StateInterface::SharedPtr, 2> elbow_state_handles_;

  struct SensorStatePull {
    std::string name;
    hardware_interface::StateInterface::SharedPtr handle;
    size_t index;
  };
  std::vector<SensorStatePull> force_torque_sensor_states_;
};
}  // namespace franka_hardware
