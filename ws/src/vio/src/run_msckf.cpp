// Run stereo MSCKF visual-inertial odometry on a EuRoC sequence.
//
//   run_msckf <sequence dir> <output.tum> [seconds]
//
// Starts from the ground-truth pose and velocity at the first ground-truth sample (biases
// start at zero and are estimated), then runs IMU propagation + feature updates and writes
// the estimated IMU pose at every camera frame.

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <map>
#include <string>

#include <opencv2/imgcodecs.hpp>

#include "vio/camera.hpp"
#include "vio/euroc.hpp"
#include "vio/msckf.hpp"
#include "vio/stereo_tracker.hpp"

int main(int argc, char ** argv)
{
  if (argc < 3) {
    std::cerr << "usage: run_msckf <sequence dir> <output.tum> [seconds]\n";
    return 2;
  }
  const std::string sequence = argv[1];
  const double max_seconds = argc > 3 ? std::stod(argv[3]) : 1e9;

  const auto cam0 = vio::load_camera(sequence, "cam0");
  const auto cam1 = vio::load_camera(sequence, "cam1");
  const auto imu = vio::load_imu(sequence);
  const auto truth = vio::load_ground_truth(sequence);
  const auto left_list = vio::load_image_list(sequence, "cam0");
  std::map<int64_t, std::string> right_by_time;
  for (const auto & e : vio::load_image_list(sequence, "cam1")) {
    right_by_time[e.t] = e.path;
  }

  vio::StereoTracker tracker(cam0, cam1);
  vio::Msckf filter(cam0, cam1);
  const auto & start = truth.front();

  // Static initialisation: EuRoC's IMU recording starts 1-2 s before ground truth, while the
  // drone is still. A stationary gyro should read zero, so its average there is the gyro bias.
  // Judged by typical spread (standard deviation), not single samples: rotor vibration causes
  // momentary spikes even when the drone is not rotating. Uses IMU data only.
  Eigen::Vector3d gyro_bias = Eigen::Vector3d::Zero();
  {
    std::vector<Eigen::Vector3d> window;
    double accel_norm = 0;
    for (const auto & s : imu) {
      if (s.t < start.t) {
        window.push_back(s.gyro);
        accel_norm += s.accel.norm();
      }
    }
    accel_norm /= std::max<size_t>(1, window.size());
    if (window.size() >= 100) {
      Eigen::Vector3d mean = Eigen::Vector3d::Zero();
      for (const auto & g : window) {
        mean += g;
      }
      mean /= double(window.size());
      double var = 0;
      for (const auto & g : window) {
        var += (g - mean).squaredNorm();
      }
      const double spread = std::sqrt(var / double(window.size()));
      // Rotors running make the gyro jitter (~0.08 rad/s here), so allow up to 0.15; the
      // accelerometer must also read about 1 g, i.e. no sustained acceleration.
      if (spread < 0.15 && std::abs(accel_norm - 9.81) < 0.3) {
        gyro_bias = mean;
        std::cout << "static start (" << window.size() / 200.0 << " s, gyro spread " << spread
                  << " rad/s): gyro bias " << gyro_bias.transpose() << "\n";
      } else {
        std::cout << "not still before start (gyro spread " << spread << ", |accel| " << accel_norm
                  << "): gyro bias starts at zero\n";
      }
    } else {
      std::cout << "no IMU data before start: gyro bias starts at zero\n";
    }
  }
  filter.initialize(start.t, start.p, start.q, start.v, gyro_bias);

  // Debugging: VIO_GT_CLONES=1 replaces every camera-frame clone with the ground-truth pose,
  // to test the measurement geometry independently of the estimator.
  if (std::getenv("VIO_GT_CLONES")) {
    filter.debug_clone_hook = [&](int64_t t) {
      auto it = std::lower_bound(truth.begin(), truth.end(), t,
          [](const vio::GroundTruth & g, int64_t x) {return g.t < x;});
      if (it == truth.end()) {
        return;
      }
      const std::string mode = std::getenv("VIO_GT_CLONES");
      const Eigen::Matrix3d R = mode == "pos" ? filter.orientation().toRotationMatrix()
                                              : it->q.toRotationMatrix();
      const Eigen::Vector3d p = mode == "rot" ? filter.position() : it->p;
      filter.debug_set_latest_clone(R, p);
    };
    std::cout << "DEBUG: clones use ground-truth poses\n";
  }

  // First IMU sample at or after the start.
  size_t k = 0;
  while (k + 1 < imu.size() && imu[k].t < start.t) {
    ++k;
  }
  vio::ImuSample last = imu[k];
  last.t = start.t;

  std::vector<vio::Pose> poses;
  double ms_tracking = 0, ms_filter = 0, ms_io = 0;
  for (const auto & entry : left_list) {
    if (entry.t <= start.t) {
      continue;
    }
    if ((entry.t - start.t) * 1e-9 > max_seconds) {
      break;
    }
    const auto r = right_by_time.find(entry.t);
    if (r == right_by_time.end()) {
      continue;
    }

    const auto t0 = std::chrono::steady_clock::now();
    // IMU up to the image time; the final partial step uses an interpolated sample.
    while (k < imu.size() && imu[k].t <= entry.t) {
      filter.propagate(last, imu[k]);
      last = imu[k++];
    }
    if (k < imu.size() && last.t < entry.t) {
      const double a = double(entry.t - last.t) / double(imu[k].t - last.t);
      vio::ImuSample mid{entry.t, last.gyro + a * (imu[k].gyro - last.gyro),
        last.accel + a * (imu[k].accel - last.accel)};
      filter.propagate(last, mid);
      last = mid;
    }

    const auto t_io = std::chrono::steady_clock::now();
    const cv::Mat left = cv::imread(entry.path, cv::IMREAD_GRAYSCALE);
    const cv::Mat right = cv::imread(r->second, cv::IMREAD_GRAYSCALE);
    if (left.empty() || right.empty()) {
      continue;
    }
    const auto t1 = std::chrono::steady_clock::now();
    const auto features = tracker.process(left, right);
    const auto t2 = std::chrono::steady_clock::now();
    filter.process_frame(entry.t, features);
    const auto t3 = std::chrono::steady_clock::now();
    ms_tracking += std::chrono::duration<double, std::milli>(t2 - t1).count();
    ms_filter += std::chrono::duration<double, std::milli>(t3 - t2).count() +
      std::chrono::duration<double, std::milli>(t_io - t0).count();
    ms_io += std::chrono::duration<double, std::milli>(t1 - t_io).count();
    poses.push_back({entry.t, filter.position(), filter.orientation()});
  }

  vio::save_tum(argv[2], poses);
  const double n = std::max<size_t>(1, poses.size());
  std::cout << poses.size() << " frames, " << ms_tracking / n << " ms tracking + " << ms_filter / n
            << " ms filter per frame (+" << ms_io / n << " ms reading images); " << filter.stats.updates << " updates, "
            << filter.stats.features_used << " features used, " << filter.stats.features_rejected
            << " rejected (few views " << filter.stats.few_views << ", behind camera "
            << filter.stats.behind_camera << ", range " << filter.stats.bad_range << ", reprojection "
            << filter.stats.bad_reprojection << ", chi-square " << filter.stats.chi2
            << "); mean worst reprojection "
            << filter.stats.reprojection_px_sum / std::max(1L, filter.stats.reprojection_count) << " px\n"
            << "final gyro bias " << filter.gyro_bias().transpose() << ", accel bias "
            << filter.accel_bias().transpose() << "\n";
  return 0;
}
