// Stereo feature tracking: the "eyes" of visual-inertial odometry.
//
// Each frame:
//  1. follow last frame's corners into the new left image (KLT optical flow), keeping only
//     points that track back to where they started (forward-backward check);
//  2. reject points whose motion disagrees with the rest (RANSAC on the epipolar constraint);
//  3. top up with new corners in empty parts of the image;
//  4. find each corner in the right image, keeping only matches consistent with the known
//     stereo geometry. A stereo match gives the point's depth.
#pragma once

#include <cstdint>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "vio/camera.hpp"

namespace vio
{

struct TrackerParams
{
  int max_features = 150;
  int min_distance = 20;          // px between corners
  double fb_threshold = 0.5;      // px, forward-backward tracking error
  double ransac_threshold = 1.0;  // px
  double stereo_threshold = 2.0;  // px, distance from the epipolar line
};

struct Observation
{
  uint64_t id = 0;
  int track_length = 0;                                 // frames this feature has been seen in
  cv::Point2f left_px;                                  // raw pixel in the left image
  Eigen::Vector2d left = Eigen::Vector2d::Zero();       // normalised, undistorted (left camera)
  bool has_right = false;
  cv::Point2f right_px;
  Eigen::Vector2d right = Eigen::Vector2d::Zero();
};

class StereoTracker
{
public:
  StereoTracker(const Camera & left, const Camera & right, const TrackerParams & params = {});

  std::vector<Observation> process(const cv::Mat & left, const cv::Mat & right);

private:
  void reject_outliers(const std::vector<cv::Point2f> & from, std::vector<cv::Point2f> & to,
    std::vector<uint64_t> & ids, std::vector<int> & lengths);
  void detect(const cv::Mat & image);
  void match_stereo(const cv::Mat & left, const cv::Mat & right, std::vector<Observation> & out);

  Camera left_cam_, right_cam_;
  TrackerParams params_;
  Eigen::Matrix3d essential_;  // x_right^T E x_left = 0 for normalised coordinates
  cv::Ptr<cv::CLAHE> clahe_;

  cv::Mat previous_;
  std::vector<cv::Point2f> points_;
  std::vector<uint64_t> ids_;
  std::vector<int> lengths_;
  uint64_t next_id_ = 0;
};

}  // namespace vio
