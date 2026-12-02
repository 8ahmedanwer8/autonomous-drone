// Strapdown IMU integration: the "prediction" half of a visual-inertial filter.
//
// Between two IMU samples, rotate by the measured angular rate, then rotate the measured
// specific force into the world, add gravity back, and integrate twice for velocity and
// position. Uses the average of the two samples (midpoint rule), which is second-order accurate.
#pragma once

#include <cmath>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "vio/euroc.hpp"

namespace vio
{

struct ImuState
{
  Eigen::Vector3d p = Eigen::Vector3d::Zero();
  Eigen::Vector3d v = Eigen::Vector3d::Zero();
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();  // body -> world
  Eigen::Vector3d bg = Eigen::Vector3d::Zero();
  Eigen::Vector3d ba = Eigen::Vector3d::Zero();
};

inline const Eigen::Vector3d kGravity(0.0, 0.0, -9.81);

// Rotation by angle-axis vector w*dt (the exponential map of SO(3)).
inline Eigen::Quaterniond exp_rotation(const Eigen::Vector3d & theta)
{
  const double angle = theta.norm();
  if (angle < 1e-12) {
    return Eigen::Quaterniond(1.0, 0.5 * theta.x(), 0.5 * theta.y(), 0.5 * theta.z()).normalized();
  }
  return Eigen::Quaterniond(Eigen::AngleAxisd(angle, theta / angle));
}

inline void propagate(ImuState & s, const ImuSample & a, const ImuSample & b)
{
  const double dt = (b.t - a.t) * 1e-9;
  if (dt <= 0) {
    return;
  }
  const Eigen::Quaterniond q0 = s.q;
  const Eigen::Vector3d w = 0.5 * (a.gyro + b.gyro) - s.bg;
  s.q = (q0 * exp_rotation(w * dt)).normalized();
  // Average world-frame acceleration over the step, using the rotation at each end.
  const Eigen::Vector3d acc = 0.5 * (q0 * (a.accel - s.ba) + s.q * (b.accel - s.ba)) + kGravity;
  s.p += s.v * dt + 0.5 * acc * dt * dt;
  s.v += acc * dt;
}

}  // namespace vio
