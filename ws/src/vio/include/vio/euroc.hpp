// Reading the EuRoC MAV dataset (ASL format: <sequence>/mav0/...).
//
// Frames: S is the IMU ("sensor/body") frame, R is the world frame of the ground-truth
// system, with z up (gravity along -z). All timestamps are nanoseconds.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace vio
{

struct ImuSample
{
  int64_t t;
  Eigen::Vector3d gyro;   // rad/s, in S
  Eigen::Vector3d accel;  // m/s^2 specific force (gravity included), in S
};

struct GroundTruth
{
  int64_t t;
  Eigen::Vector3d p;      // position of S in R
  Eigen::Quaterniond q;   // rotation S -> R
  Eigen::Vector3d v;      // velocity in R
  Eigen::Vector3d bg, ba; // gyro and accelerometer biases estimated by the dataset authors
};

std::vector<ImuSample> load_imu(const std::string & sequence);
std::vector<GroundTruth> load_ground_truth(const std::string & sequence);

// Trajectory in TUM format ("t x y z qx qy qz qw", t in seconds), which evo reads.
struct Pose
{
  int64_t t;
  Eigen::Vector3d p;
  Eigen::Quaterniond q;
};
void save_tum(const std::string & path, const std::vector<Pose> & poses);

}  // namespace vio
