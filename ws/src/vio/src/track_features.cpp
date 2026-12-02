// Run the stereo tracker on a EuRoC sequence, print statistics, and optionally save a video.
//
//   track_features <sequence dir> [output.mp4] [seconds]

#include <chrono>
#include <iostream>
#include <map>
#include <string>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include "vio/camera.hpp"
#include "vio/stereo_tracker.hpp"

int main(int argc, char ** argv)
{
  if (argc < 2) {
    std::cerr << "usage: track_features <sequence dir> [output.mp4] [seconds]\n";
    return 2;
  }
  const std::string sequence = argv[1];
  const std::string video_path = argc > 2 ? argv[2] : "";
  const double max_seconds = argc > 3 ? std::stod(argv[3]) : 1e9;

  const auto cam0 = vio::load_camera(sequence, "cam0");
  const auto cam1 = vio::load_camera(sequence, "cam1");
  const auto left_list = vio::load_image_list(sequence, "cam0");
  const auto right_list = vio::load_image_list(sequence, "cam1");
  std::map<int64_t, std::string> right_by_time;
  for (const auto & e : right_list) {
    right_by_time[e.t] = e.path;
  }

  vio::StereoTracker tracker(cam0, cam1);
  cv::VideoWriter video;
  std::map<uint64_t, cv::Point2f> last_seen;
  long frames = 0, features = 0, stereo = 0, length_sum = 0;
  double ms_total = 0;

  for (const auto & entry : left_list) {
    if ((entry.t - left_list.front().t) * 1e-9 > max_seconds) {
      break;
    }
    const auto r = right_by_time.find(entry.t);
    if (r == right_by_time.end()) {
      continue;  // cameras are hardware-synchronised; skip any unmatched frame
    }
    const cv::Mat left = cv::imread(entry.path, cv::IMREAD_GRAYSCALE);
    const cv::Mat right = cv::imread(r->second, cv::IMREAD_GRAYSCALE);
    if (left.empty() || right.empty()) {
      continue;
    }

    const auto start = std::chrono::steady_clock::now();
    const auto obs = tracker.process(left, right);
    ms_total += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    ++frames;
    features += obs.size();
    for (const auto & o : obs) {
      stereo += o.has_right;
      length_sum += o.track_length;
    }

    if (!video_path.empty()) {
      cv::Mat l, rr, canvas;
      cv::cvtColor(left, l, cv::COLOR_GRAY2BGR);
      cv::cvtColor(right, rr, cv::COLOR_GRAY2BGR);
      std::map<uint64_t, cv::Point2f> seen;
      for (const auto & o : obs) {
        // Colour by track age: red = new, green = followed for 20+ frames.
        const double age = std::min(1.0, o.track_length / 20.0);
        const cv::Scalar colour(0, 255 * age, 255 * (1 - age));
        if (auto it = last_seen.find(o.id); it != last_seen.end()) {
          cv::line(l, it->second, o.left_px, colour, 1, cv::LINE_AA);
        }
        cv::circle(l, o.left_px, 3, colour, -1, cv::LINE_AA);
        if (o.has_right) {
          cv::circle(rr, o.right_px, 3, colour, -1, cv::LINE_AA);
        }
        seen[o.id] = o.left_px;
      }
      last_seen = seen;
      cv::hconcat(l, rr, canvas);
      if (!video.isOpened()) {
        video.open(video_path, cv::VideoWriter::fourcc('m', 'p', '4', 'v'), 20, canvas.size());
      }
      video.write(canvas);
    }
  }

  if (frames == 0) {
    std::cerr << "no frames processed\n";
    return 1;
  }
  std::cout << frames << " frames: " << features / double(frames) << " features per frame, "
            << 100.0 * stereo / features << "% matched in the right image, mean track length "
            << length_sum / double(features) << " frames, " << ms_total / frames << " ms per frame\n";
  return 0;
}
