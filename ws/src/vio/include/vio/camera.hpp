// EuRoC camera calibration (mav0/camN/sensor.yaml) and image lists.
//
// Model: pinhole with radial-tangential distortion. T_BS is the camera's pose in the body (IMU)
// frame: it maps points from camera coordinates to body coordinates.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>

namespace vio
{

struct Camera
{
  int width = 0, height = 0;
  double fu = 0, fv = 0, cu = 0, cv = 0;
  cv::Mat K;     // 3x3 intrinsic matrix
  cv::Mat dist;  // k1, k2, p1, p2
  Eigen::Isometry3d T_BS = Eigen::Isometry3d::Identity();

  // Pixel -> normalised image coordinates (x/z, y/z), removing lens distortion.
  std::vector<cv::Point2f> undistort(const std::vector<cv::Point2f> & pixels) const;
};

Camera load_camera(const std::string & sequence, const std::string & name);  // "cam0" / "cam1"

struct ImageEntry
{
  int64_t t;
  std::string path;
};
std::vector<ImageEntry> load_image_list(const std::string & sequence, const std::string & name);

}  // namespace vio
