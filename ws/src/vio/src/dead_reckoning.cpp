// IMU-only dead reckoning on a EuRoC sequence: the baseline that VIO has to beat.
//
//   dead_reckoning <sequence dir> <output.tum> [seconds]
//
// Starts from the ground-truth state (pose, velocity, biases) and integrates the IMU alone.
// Without any correction, small errors grow quickly: position error grows roughly with t^2
// from accelerometer bias, and t^3 from tilt (gyro) errors.

#include <iostream>
#include <string>

#include "vio/euroc.hpp"
#include "vio/imu_integrator.hpp"

int main(int argc, char ** argv)
{
  if (argc < 3) {
    std::cerr << "usage: dead_reckoning <sequence dir> <output.tum> [seconds]\n";
    return 2;
  }
  const std::string sequence = argv[1];
  const double max_seconds = argc > 3 ? std::stod(argv[3]) : 1e9;

  const auto imu = vio::load_imu(sequence);
  const auto truth = vio::load_ground_truth(sequence);
  if (imu.size() < 2 || truth.empty()) {
    std::cerr << "no data\n";
    return 1;
  }

  // Ground truth starts a little after the IMU: begin at the first IMU sample after it.
  const auto & start = truth.front();
  size_t i = 0;
  while (i + 1 < imu.size() && imu[i].t < start.t) {
    ++i;
  }
  vio::ImuState state{start.p, start.v, start.q, start.bg, start.ba};

  std::vector<vio::Pose> poses{{imu[i].t, state.p, state.q}};
  for (; i + 1 < imu.size(); ++i) {
    if ((imu[i + 1].t - start.t) * 1e-9 > max_seconds) {
      break;
    }
    vio::propagate(state, imu[i], imu[i + 1]);
    poses.push_back({imu[i + 1].t, state.p, state.q});
  }
  vio::save_tum(argv[2], poses);
  std::cout << "integrated " << poses.size() << " IMU samples over "
            << (poses.back().t - poses.front().t) * 1e-9 << " s\n";
  return 0;
}
