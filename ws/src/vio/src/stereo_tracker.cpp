#include "vio/stereo_tracker.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

namespace vio
{
namespace
{
template<typename T>
void keep(std::vector<T> & v, const std::vector<uchar> & mask)
{
  size_t j = 0;
  for (size_t i = 0; i < v.size(); ++i) {
    if (mask[i]) {
      v[j++] = v[i];
    }
  }
  v.resize(j);
}

Eigen::Matrix3d skew(const Eigen::Vector3d & v)
{
  Eigen::Matrix3d m;
  m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
  return m;
}

// LK from a to b, then back again; keep points that return within `threshold` px.
std::vector<uchar> track(const cv::Mat & a, const cv::Mat & b, const std::vector<cv::Point2f> & pa,
  std::vector<cv::Point2f> & pb, double threshold, bool use_guess)
{
  std::vector<uchar> ok(pa.size(), 0), back_ok;
  if (pa.empty()) {
    return ok;
  }
  std::vector<float> err;
  const cv::Size window(21, 21);
  const cv::TermCriteria stop(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 30, 0.01);
  cv::calcOpticalFlowPyrLK(a, b, pa, pb, ok, err, window, 3, stop,
    use_guess ? cv::OPTFLOW_USE_INITIAL_FLOW : 0);
  std::vector<cv::Point2f> back = pa;
  cv::calcOpticalFlowPyrLK(b, a, pb, back, back_ok, err, window, 3, stop, cv::OPTFLOW_USE_INITIAL_FLOW);
  const cv::Rect inside(0, 0, b.cols, b.rows);
  for (size_t i = 0; i < pa.size(); ++i) {
    ok[i] = ok[i] && back_ok[i] && cv::norm(back[i] - pa[i]) < threshold && inside.contains(pb[i]);
  }
  return ok;
}
}  // namespace

StereoTracker::StereoTracker(const Camera & left, const Camera & right, const TrackerParams & params)
: left_cam_(left), right_cam_(right), params_(params), clahe_(cv::createCLAHE(2.0, cv::Size(8, 8)))
{
  // Pose of the left camera in the right camera's frame: T_RL = T_BR^-1 * T_BL.
  const Eigen::Isometry3d T_rl = right.T_BS.inverse() * left.T_BS;
  essential_ = skew(T_rl.translation()) * T_rl.rotation();
}

std::vector<Observation> StereoTracker::process(const cv::Mat & left_raw, const cv::Mat & right_raw)
{
  // Even out the exposure, so the same corner looks alike from frame to frame.
  cv::Mat left, right;
  clahe_->apply(left_raw, left);
  clahe_->apply(right_raw, right);

  if (!previous_.empty() && !points_.empty()) {
    std::vector<cv::Point2f> moved;
    auto ok = track(previous_, left, points_, moved, params_.fb_threshold, false);
    std::vector<cv::Point2f> from = points_;
    keep(from, ok);
    keep(moved, ok);
    keep(ids_, ok);
    keep(lengths_, ok);
    reject_outliers(from, moved, ids_, lengths_);
    points_ = moved;
    for (auto & n : lengths_) {
      ++n;
    }
  }
  detect(left);

  std::vector<Observation> out;
  const auto normalised = left_cam_.undistort(points_);
  for (size_t i = 0; i < points_.size(); ++i) {
    Observation o;
    o.id = ids_[i];
    o.track_length = lengths_[i];
    o.left_px = points_[i];
    o.left = {normalised[i].x, normalised[i].y};
    out.push_back(o);
  }
  match_stereo(left, right, out);
  previous_ = left;
  return out;
}

void StereoTracker::reject_outliers(const std::vector<cv::Point2f> & from, std::vector<cv::Point2f> & to,
  std::vector<uint64_t> & ids, std::vector<int> & lengths)
{
  if (to.size() < 8) {
    return;
  }
  // RANSAC on undistorted points, scaled back to pixel units so the threshold means pixels.
  auto a = left_cam_.undistort(from), b = left_cam_.undistort(to);
  for (auto * pts : {&a, &b}) {
    for (auto & p : *pts) {
      p = {static_cast<float>(p.x * left_cam_.fu + left_cam_.cu),
        static_cast<float>(p.y * left_cam_.fv + left_cam_.cv)};
    }
  }
  std::vector<uchar> inlier;
  cv::findFundamentalMat(a, b, cv::FM_RANSAC, params_.ransac_threshold, 0.99, inlier);
  if (inlier.size() == to.size()) {
    keep(to, inlier);
    keep(ids, inlier);
    keep(lengths, inlier);
  }
}

void StereoTracker::detect(const cv::Mat & image)
{
  const int wanted = params_.max_features - static_cast<int>(points_.size());
  if (wanted <= 0) {
    return;
  }
  // Only look away from corners we already track, so features spread over the image.
  cv::Mat mask(image.size(), CV_8UC1, cv::Scalar(255));
  for (const auto & p : points_) {
    cv::circle(mask, p, params_.min_distance, cv::Scalar(0), -1);
  }
  std::vector<cv::Point2f> corners;
  cv::goodFeaturesToTrack(image, corners, wanted, 0.01, params_.min_distance, mask);
  for (const auto & c : corners) {
    points_.push_back(c);
    ids_.push_back(next_id_++);
    lengths_.push_back(1);
  }
}

void StereoTracker::match_stereo(const cv::Mat & left, const cv::Mat & right, std::vector<Observation> & out)
{
  std::vector<cv::Point2f> in_right = points_;  // start the search at the same pixel
  const auto ok = track(left, right, points_, in_right, params_.fb_threshold, true);
  const auto normalised = right_cam_.undistort(in_right);
  for (size_t i = 0; i < out.size(); ++i) {
    if (!ok[i]) {
      continue;
    }
    // Epipolar check: a correct match lies on the line that the left point projects to.
    const Eigen::Vector3d xl(out[i].left.x(), out[i].left.y(), 1.0);
    const Eigen::Vector3d xr(normalised[i].x, normalised[i].y, 1.0);
    const Eigen::Vector3d line = essential_ * xl;
    const double distance = std::abs(xr.dot(line)) / line.head<2>().norm() * right_cam_.fu;
    if (distance < params_.stereo_threshold) {
      out[i].has_right = true;
      out[i].right_px = in_right[i];
      out[i].right = {normalised[i].x, normalised[i].y};
    }
  }
}

}  // namespace vio
