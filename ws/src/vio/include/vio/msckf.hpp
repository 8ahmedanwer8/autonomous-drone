// Multi-State Constraint Kalman Filter (MSCKF) for stereo visual-inertial odometry.
//
// After Mourikis & Roumeliotis (ICRA 2007) and the stereo version of Sun et al. (RA-L 2018).
//
// The filter keeps the IMU state plus copies ("clones") of the IMU pose at recent camera frames.
// Feature positions are NOT kept in the state: when a feature's track ends, it is triangulated
// from all the clones that saw it, and the disagreement between where it should have appeared and
// where it was seen becomes a constraint on those clones. Projecting out the feature-position
// error (null-space projection) leaves a constraint on the poses alone.
//
// Errors are defined as: R = R_hat * Exp(dtheta) (rotation error in the body frame),
// and additive for velocity, position and biases. IMU error-state order:
// [dtheta(0-2), dv(3-5), dp(6-8), dbg(9-11), dba(12-14)], then 6 per clone: [dtheta, dp].
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "vio/camera.hpp"
#include "vio/euroc.hpp"
#include "vio/stereo_tracker.hpp"

namespace vio
{

struct MsckfParams
{
  // IMU noise, continuous time (per sqrt(Hz)). EuRoC's datasheet values are ~10x smaller;
  // inflating them is standard, to cover unmodelled effects (vibration, timing, scale errors).
  double gyro_noise = 0.005;       // rad/s/sqrt(Hz)
  double accel_noise = 0.05;       // m/s^2/sqrt(Hz)
  double gyro_bias_noise = 0.001;  // rad/s^2/sqrt(Hz)
  double accel_bias_noise = 0.01;  // m/s^3/sqrt(Hz)
  double pixel_noise = 1.5;        // px (converted to normalised coordinates with the focal length)
  int max_clones = 20;
  int min_track = 3;               // clones a feature must be seen in before it is used
  // Use a feature once it has been seen this many times, even if still tracked (then restart
  // its track). Without this the first update comes too late: by the time tracks end, an
  // unknown accelerometer bias has already moved the estimate too far to triangulate.
  int max_track = 6;
};

class Msckf
{
public:
  Msckf(const Camera & left, const Camera & right, const MsckfParams & params = {});

  // Start from a known state (position, orientation, velocity) and an initial gyro bias
  // (e.g. the average gyro reading while stationary). The accelerometer bias starts at zero.
  void initialize(int64_t t, const Eigen::Vector3d & p, const Eigen::Quaterniond & q,
    const Eigen::Vector3d & v, const Eigen::Vector3d & gyro_bias = Eigen::Vector3d::Zero());

  void propagate(const ImuSample & a, const ImuSample & b);
  // One stereo frame of tracked features, at the time the IMU has been propagated to.
  void process_frame(int64_t t, const std::vector<Observation> & features);

  // Debugging only: overwrite the newest clone's pose (e.g. with ground truth).
  void debug_set_latest_clone(const Eigen::Matrix3d & R, const Eigen::Vector3d & p)
  {
    if (!clones_.empty()) {clones_.back().R = R; clones_.back().p = p;}
  }
  std::function<void(int64_t)> debug_clone_hook;

  Eigen::Vector3d position() const {return p_;}
  Eigen::Quaterniond orientation() const {return Eigen::Quaterniond(R_);}
  Eigen::Vector3d gyro_bias() const {return bg_;}
  Eigen::Vector3d accel_bias() const {return ba_;}
  int64_t time() const {return t_;}

  struct Stats
  {
    long updates = 0, features_used = 0, features_rejected = 0;
    // Why features were rejected (for debugging).
    long few_views = 0, behind_camera = 0, bad_range = 0, bad_reprojection = 0, chi2 = 0;
    double reprojection_px_sum = 0;
    long reprojection_count = 0;
  } stats;

private:
  struct Clone
  {
    uint64_t id;
    int64_t t;
    Eigen::Matrix3d R;
    Eigen::Vector3d p;
  };
  struct FeatureObs
  {
    uint64_t clone_id;
    Eigen::Vector2d left;
    bool has_right;
    Eigen::Vector2d right;
  };

  void augment();
  void remove_oldest_clone();
  bool triangulate(const std::vector<FeatureObs> & obs, Eigen::Vector3d & point);
  bool feature_jacobian(const std::vector<FeatureObs> & obs, Eigen::VectorXd & r, Eigen::MatrixXd & H);
  void update(const std::vector<std::vector<FeatureObs>> & tracks);
  void apply_correction(const Eigen::VectorXd & dx);
  int clone_index(uint64_t id) const;

  Camera left_, right_;
  MsckfParams params_;
  Eigen::Matrix3d R_bc_[2];  // camera -> body rotation, for cam0 and cam1
  Eigen::Vector3d p_bc_[2];  // camera position in the body frame

  // IMU state.
  int64_t t_ = 0;
  Eigen::Matrix3d R_ = Eigen::Matrix3d::Identity();  // body -> world
  Eigen::Vector3d v_ = Eigen::Vector3d::Zero(), p_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d bg_ = Eigen::Vector3d::Zero(), ba_ = Eigen::Vector3d::Zero();

  std::vector<Clone> clones_;
  uint64_t next_clone_id_ = 0;
  Eigen::MatrixXd P_;  // covariance, 15 + 6 * clones

  std::map<uint64_t, std::vector<FeatureObs>> tracks_;
};

}  // namespace vio
