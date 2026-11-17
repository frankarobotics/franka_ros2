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

#include <atomic>
#include <chrono>
#include <cstddef>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include <gmock/gmock.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <ros2_control_test_assets/descriptions.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "franka_example_controllers/fr3/gripper_example_controller.hpp"
#include "franka_msgs/action/grasp.hpp"
#include "franka_msgs/action/move.hpp"

namespace {

using Grasp = franka_msgs::action::Grasp;
using GraspGoalHandle = rclcpp_action::ServerGoalHandle<Grasp>;
using Move = franka_msgs::action::Move;
using MoveGoalHandle = rclcpp_action::ServerGoalHandle<Move>;
using Trigger = std_srvs::srv::Trigger;

bool waitUntil(const std::function<bool()>& predicate,
               std::chrono::milliseconds timeout = std::chrono::seconds(5)) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (predicate()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return predicate();
}

class FakeGripperServer {
 public:
  FakeGripperServer() : node_(std::make_shared<rclcpp::Node>("fake_franka_gripper_server")) {
    move_server_ = rclcpp_action::create_server<Move>(
        node_, "/franka_gripper/move",
        [](const rclcpp_action::GoalUUID&, std::shared_ptr<const Move::Goal>) {
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [this](const std::shared_ptr<MoveGoalHandle>) {
          move_cancel_count_.fetch_add(1, std::memory_order_relaxed);
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](const std::shared_ptr<MoveGoalHandle> goal_handle) {
          {
            const std::lock_guard<std::mutex> lock(mutex_);
            move_goals_.push_back(goal_handle);
          }
          move_goal_count_.fetch_add(1, std::memory_order_release);
        });

    grasp_server_ = rclcpp_action::create_server<Grasp>(
        node_, "/franka_gripper/grasp",
        [](const rclcpp_action::GoalUUID&, std::shared_ptr<const Grasp::Goal>) {
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [this](const std::shared_ptr<GraspGoalHandle>) {
          grasp_cancel_count_.fetch_add(1, std::memory_order_relaxed);
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](const std::shared_ptr<GraspGoalHandle> goal_handle) {
          {
            const std::lock_guard<std::mutex> lock(mutex_);
            last_grasp_goal_ = goal_handle;
          }
          grasp_goal_count_.fetch_add(1, std::memory_order_release);
        });

    stop_service_ = node_->create_service<Trigger>(
        "/franka_gripper/stop",
        [this](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> resp) {
          stop_call_count_.fetch_add(1, std::memory_order_release);
          resp->success = true;
        });

    executor_.add_node(node_);
    spinner_thread_ = std::thread([this]() { executor_.spin(); });
  }

  ~FakeGripperServer() {
    executor_.cancel();
    if (spinner_thread_.joinable()) {
      spinner_thread_.join();
    }
  }

  void addNode(const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr& node_base) {
    executor_.add_node(node_base);
  }

  void removeNode(const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr& node_base) {
    executor_.remove_node(node_base);
  }

  void succeedMoveGoal(std::size_t index) {
    std::shared_ptr<MoveGoalHandle> goal;
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      ASSERT_LT(index, move_goals_.size());
      goal = move_goals_[index];
    }
    ASSERT_NE(goal, nullptr);
    auto result = std::make_shared<Move::Result>();
    result->success = true;
    goal->succeed(result);
  }

  void succeedLastMoveGoal() {
    std::size_t last_index = 0;
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      ASSERT_FALSE(move_goals_.empty());
      last_index = move_goals_.size() - 1;
    }
    succeedMoveGoal(last_index);
  }

  void abortLastGraspGoal() {
    std::shared_ptr<GraspGoalHandle> goal;
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      goal = last_grasp_goal_;
    }
    ASSERT_NE(goal, nullptr);
    auto result = std::make_shared<Grasp::Result>();
    result->success = false;
    if (goal->is_canceling()) {
      goal->canceled(result);
    } else if (goal->is_active()) {
      goal->abort(result);
    }
  }

  int moveGoalCount() const { return move_goal_count_.load(std::memory_order_acquire); }
  int graspGoalCount() const { return grasp_goal_count_.load(std::memory_order_acquire); }
  int moveCancelCount() const { return move_cancel_count_.load(std::memory_order_acquire); }
  int graspCancelCount() const { return grasp_cancel_count_.load(std::memory_order_acquire); }
  int stopCallCount() const { return stop_call_count_.load(std::memory_order_acquire); }

 private:
  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Server<Move>::SharedPtr move_server_;
  rclcpp_action::Server<Grasp>::SharedPtr grasp_server_;
  rclcpp::Service<Trigger>::SharedPtr stop_service_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread spinner_thread_;

  mutable std::mutex mutex_;
  std::vector<std::shared_ptr<MoveGoalHandle>> move_goals_;
  std::shared_ptr<GraspGoalHandle> last_grasp_goal_;
  std::atomic<int> move_goal_count_{0};
  std::atomic<int> grasp_goal_count_{0};
  std::atomic<int> move_cancel_count_{0};
  std::atomic<int> grasp_cancel_count_{0};
  std::atomic<int> stop_call_count_{0};
};

}  // namespace

class GripperExampleControllerTest : public ::testing::Test {
 public:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override {
    server_ = std::make_unique<FakeGripperServer>();
    controller_ = std::make_unique<franka_example_controllers::GripperExampleController>();
    const auto result = controller_->init(
        "test_gripper_example_controller", ros2_control_test_assets::minimal_robot_urdf, 30, "",
        rclcpp::NodeOptions()
            .allow_undeclared_parameters(true)
            .automatically_declare_parameters_from_overrides(true));
    ASSERT_EQ(result, controller_interface::return_type::OK);
    server_->addNode(controller_->get_node()->get_node_base_interface());
  }

  void TearDown() override {
    if (controller_) {
      server_->removeNode(controller_->get_node()->get_node_base_interface());
      controller_.reset();
    }
    server_.reset();
  }

 protected:
  std::unique_ptr<FakeGripperServer> server_;
  std::unique_ptr<franka_example_controllers::GripperExampleController> controller_;
};

TEST_F(GripperExampleControllerTest,
       deactivation_stops_goal_resubmission_and_calls_stop_without_throwing) {
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);

  // Initial activation orders openGripper() (Move goal #1).
  ASSERT_TRUE(waitUntil([this]() { return server_->moveGoalCount() == 1; }));
  EXPECT_EQ(server_->graspGoalCount(), 0);

  // Completing Move goal #1 while active triggers graspGripper() (Grasp goal #1).
  server_->succeedLastMoveGoal();
  ASSERT_TRUE(waitUntil([this]() { return server_->graspGoalCount() == 1; }));

  // Deactivate while Grasp goal #1 is in flight; stopping via /franka_gripper/stop
  // must not also send competing action cancel requests.
  ASSERT_EQ(controller_->on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  EXPECT_TRUE(waitUntil([this]() { return server_->stopCallCount() == 1; }));
  EXPECT_EQ(server_->moveCancelCount(), 0);
  EXPECT_EQ(server_->graspCancelCount(), 0);

  // Finishing/aborting Grasp goal #1 after deactivation must not re-trigger Move goal #2.
  server_->abortLastGraspGoal();
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  EXPECT_EQ(server_->moveGoalCount(), 1);
  EXPECT_EQ(server_->graspGoalCount(), 1);
}

TEST_F(GripperExampleControllerTest,
       stale_result_from_previous_activation_does_not_toggle_after_reactivation) {
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);

  // Activation #1 orders Move goal #1 (index 0); hold it on the server without completing it yet.
  ASSERT_TRUE(waitUntil([this]() { return server_->moveGoalCount() == 1; }));
  EXPECT_EQ(server_->graspGoalCount(), 0);

  // Deactivate, then re-activate; Activation #2 orders Move goal #2 (index 1).
  ASSERT_EQ(controller_->on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  ASSERT_TRUE(waitUntil([this]() { return server_->moveGoalCount() == 2; }));
  EXPECT_EQ(server_->graspGoalCount(), 0);

  // Completing stale Move goal #1 from Activation #1 must not trigger Grasp in Activation #2.
  server_->succeedMoveGoal(0);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  EXPECT_EQ(server_->graspGoalCount(), 0);

  // Completing Move goal #2 from Activation #2 triggers Grasp goal #1 normally.
  server_->succeedMoveGoal(1);
  ASSERT_TRUE(waitUntil([this]() { return server_->graspGoalCount() == 1; }));
}
