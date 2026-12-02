#include "vio/camera.hpp"

#include <algorithm>
#include <fstream>
#include <regex>
#include <sstream>
#include <stdexcept>

#include <opencv2/calib3d.hpp>

namespace vio
{
namespace
{
// The numbers inside "[...]" after `key:` in a EuRoC sensor.yaml (comments removed first).
std::vector<double> numbers_after(const std::string & text, const std::string & key)
{
  const auto at = text.find(key + ":");
  if (at == std::string::npos) {
    throw std::runtime_error("sensor.yaml has no " + key);
  }
  const auto open = text.find('[', at), close = text.find(']', at);
  std::string inside = text.substr(open + 1, close - open - 1);
  std::replace(inside.begin(), inside.end(), ',', ' ');
  std::stringstream ss(inside);
  std::vector<double> values;
  double v;
  while (ss >> v) {
    values.push_back(v);
  }
  return values;
}
}  // namespace

Camera load_camera(const std::string & sequence, const std::string & name)
{
  const std::string path = sequence + "/mav0/" + name + "/sensor.yaml";
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("cannot open " + path);
  }
  std::stringstream raw;
  raw << file.rdbuf();
  const std::string text = std::regex_replace(raw.str(), std::regex("#[^\n]*"), "");

  Camera c;
  const auto res = numbers_after(text, "resolution");
  const auto in = numbers_after(text, "intrinsics");
  const auto d = numbers_after(text, "distortion_coefficients");
  const auto T = numbers_after(text, "data");
  if (res.size() != 2 || in.size() != 4 || d.size() != 4 || T.size() != 16) {
    throw std::runtime_error("unexpected calibration format in " + path);
  }
  c.width = static_cast<int>(res[0]);
  c.height = static_cast<int>(res[1]);
  c.fu = in[0];
  c.fv = in[1];
  c.cu = in[2];
  c.cv = in[3];
  c.K = (cv::Mat_<double>(3, 3) << c.fu, 0, c.cu, 0, c.fv, c.cv, 0, 0, 1);
  c.dist = (cv::Mat_<double>(1, 4) << d[0], d[1], d[2], d[3]);
  Eigen::Matrix4d m;
  for (int i = 0; i < 16; ++i) {
    m(i / 4, i % 4) = T[i];
  }
  c.T_BS.matrix() = m;
  return c;
}

std::vector<cv::Point2f> Camera::undistort(const std::vector<cv::Point2f> & pixels) const
{
  std::vector<cv::Point2f> out;
  if (!pixels.empty()) {
    cv::undistortPoints(pixels, out, K, dist);
  }
  return out;
}

std::vector<ImageEntry> load_image_list(const std::string & sequence, const std::string & name)
{
  const std::string dir = sequence + "/mav0/" + name;
  std::ifstream file(dir + "/data.csv");
  if (!file) {
    throw std::runtime_error("cannot open " + dir + "/data.csv");
  }
  std::vector<ImageEntry> out;
  std::string line;
  while (std::getline(file, line)) {
    if (line.empty() || line[0] == '#') {
      continue;
    }
    const auto comma = line.find(',');
    std::string filename = line.substr(comma + 1);
    filename.erase(filename.find_last_not_of(" \r\n") + 1);
    out.push_back({std::stoll(line.substr(0, comma)), dir + "/data/" + filename});
  }
  return out;
}

}  // namespace vio
