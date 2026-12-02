#include "vio/euroc.hpp"

#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace vio
{
namespace
{
// Rows of a EuRoC CSV file as numbers. Lines starting with '#' are headers.
std::vector<std::vector<double>> read_csv(const std::string & path)
{
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("cannot open " + path);
  }
  std::vector<std::vector<double>> rows;
  std::string line;
  while (std::getline(file, line)) {
    if (line.empty() || line[0] == '#') {
      continue;
    }
    std::vector<double> row;
    std::stringstream ss(line);
    std::string cell;
    while (std::getline(ss, cell, ',')) {
      row.push_back(std::stod(cell));
    }
    rows.push_back(std::move(row));
  }
  return rows;
}

// Timestamps are 19-digit nanosecond integers: too long for a double, so parse them separately.
std::vector<int64_t> read_timestamps(const std::string & path)
{
  std::ifstream file(path);
  std::vector<int64_t> stamps;
  std::string line;
  while (std::getline(file, line)) {
    if (!line.empty() && line[0] != '#') {
      stamps.push_back(std::stoll(line.substr(0, line.find(','))));
    }
  }
  return stamps;
}
}  // namespace

std::vector<ImuSample> load_imu(const std::string & sequence)
{
  const std::string path = sequence + "/mav0/imu0/data.csv";
  const auto rows = read_csv(path);
  const auto stamps = read_timestamps(path);
  std::vector<ImuSample> out;
  out.reserve(rows.size());
  for (size_t i = 0; i < rows.size(); ++i) {
    const auto & r = rows[i];
    out.push_back({stamps[i], {r[1], r[2], r[3]}, {r[4], r[5], r[6]}});
  }
  return out;
}

std::vector<GroundTruth> load_ground_truth(const std::string & sequence)
{
  const std::string path = sequence + "/mav0/state_groundtruth_estimate0/data.csv";
  const auto rows = read_csv(path);
  const auto stamps = read_timestamps(path);
  std::vector<GroundTruth> out;
  out.reserve(rows.size());
  for (size_t i = 0; i < rows.size(); ++i) {
    const auto & r = rows[i];
    GroundTruth g;
    g.t = stamps[i];
    g.p = {r[1], r[2], r[3]};
    g.q = Eigen::Quaterniond(r[4], r[5], r[6], r[7]).normalized();  // file order: w, x, y, z
    g.v = {r[8], r[9], r[10]};
    g.bg = {r[11], r[12], r[13]};
    g.ba = {r[14], r[15], r[16]};
    out.push_back(g);
  }
  return out;
}

void save_tum(const std::string & path, const std::vector<Pose> & poses)
{
  std::ofstream file(path);
  file << std::fixed << std::setprecision(9);
  for (const auto & pose : poses) {
    file << pose.t * 1e-9 << ' ' << pose.p.x() << ' ' << pose.p.y() << ' ' << pose.p.z() << ' '
         << pose.q.x() << ' ' << pose.q.y() << ' ' << pose.q.z() << ' ' << pose.q.w() << '\n';
  }
}

}  // namespace vio
