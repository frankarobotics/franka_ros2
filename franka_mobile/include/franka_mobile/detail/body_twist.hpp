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

#pragma once

#include <cmath>

#include <Eigen/Dense>

namespace franka_mobile {
namespace detail {

/**
 * @brief Yaw of a planar orientation [rad], in (-pi, pi].
 */
inline double yawOf(const Eigen::Quaterniond& q) {
  return std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()),
                    1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
}

/**
 * @brief Body-frame twist (vx, vy, wz) that moves a planar base from pose 0 to pose 1 in dt.
 *
 * nav_msgs/Odometry expresses its twist in child_frame_id (the base), so the odom-frame
 * displacement is rotated into the base's axes at the mid-heading:
 * \f$ v_b = R(\psi_0 + \Delta\psi/2)^\top \, \Delta p / \Delta t \f$, exact up to a factor
 * \f$ \mathrm{sinc}(\Delta\psi/2) \f$ for a constant twist.
 *
 * @param p0, q0  Pose at the start, in the odometry frame.
 * @param p1, q1  Pose at the end, in the odometry frame.
 * @param dt      Elapsed time [s]; must be positive.
 */
inline Eigen::Vector3d bodyTwist(const Eigen::Vector3d& p0,
                                 const Eigen::Quaterniond& q0,
                                 const Eigen::Vector3d& p1,
                                 const Eigen::Quaterniond& q1,
                                 double dt) {
  const double yaw0 = yawOf(q0);
  const double dyaw = std::remainder(yawOf(q1) - yaw0, 2.0 * M_PI);
  const Eigen::Vector2d displacement =
      Eigen::Rotation2Dd(-(yaw0 + 0.5 * dyaw)) * (p1 - p0).head<2>();
  return {displacement.x() / dt, displacement.y() / dt, dyaw / dt};
}

/**
 * @brief Stateful planar pose differentiator producing body-frame twists (vx, vy, wz).
 *
 * The first update after construction or reseed() captures the baseline pose and returns zero
 * twist so an inactive gap cannot spike the output. Subsequent updates with dt > 0 return
 * bodyTwist() over the elapsed time since the last pose (including any positive durations
 * recorded via skip()) and advance the stored pose. When dt <= 0, the stored pose advances to
 * the new sample, any accumulated skipped duration is cleared, and zero twist is returned so
 * the following positive-dt step does not spike across a clock glitch.
 */
class ClosedLoopTwist {
 public:
  /**
   * @brief Marks the next update() call as a baseline seed instead of a differentiation step.
   */
  void reseed() {
    needs_seed_ = true;
    pending_dt_ = 0.0;
  }

  /**
   * @brief Records a cycle whose pose read was skipped so the next valid update() divides by
   *        the full elapsed time instead of a single cycle period.
   *
   * @param dt  Elapsed time [s] for the skipped cycle; non-positive values and calls prior to
   *            the initial seed are ignored.
   */
  void skip(double dt) {
    if (!needs_seed_ && dt > 0.0) {
      pending_dt_ += dt;
    }
  }

  /**
   * @brief Updates the differentiator with a new pose in the odometry frame.
   *
   * @param p   Current position in the odometry frame.
   * @param q   Current orientation in the odometry frame.
   * @param dt  Elapsed time [s] since the previous cycle.
   * @return Body-frame twist (vx, vy, wz), or zero when seeding or when dt <= 0.
   */
  Eigen::Vector3d update(const Eigen::Vector3d& p, const Eigen::Quaterniond& q, double dt) {
    if (needs_seed_) {
      p_ = p;
      q_ = q;
      pending_dt_ = 0.0;
      needs_seed_ = false;
      return Eigen::Vector3d::Zero();
    }
    if (dt <= 0.0) {
      p_ = p;
      q_ = q;
      pending_dt_ = 0.0;
      return Eigen::Vector3d::Zero();
    }
    const double total_dt = pending_dt_ + dt;
    pending_dt_ = 0.0;
    const Eigen::Vector3d twist = bodyTwist(p_, q_, p, q, total_dt);
    p_ = p;
    q_ = q;
    return twist;
  }

 private:
  Eigen::Vector3d p_{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond q_{Eigen::Quaterniond::Identity()};
  double pending_dt_{0.0};
  bool needs_seed_{true};
};

}  // namespace detail
}  // namespace franka_mobile
