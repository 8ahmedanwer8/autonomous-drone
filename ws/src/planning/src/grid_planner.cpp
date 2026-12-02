#include "planning/grid_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace planning
{

InflatedGrid::InflatedGrid(
  const GridConfig & config, const std::vector<Eigen::Vector3d> & obstacles,
  const Eigen::Vector3d & start, const Eigen::Vector3d & goal)
: config_(config)
{
  const double r = config_.resolution;
  Eigen::Vector3d lo = start.cwiseMin(goal).array() - config_.margin;
  Eigen::Vector3d hi = start.cwiseMax(goal).array() + config_.margin;
  lo.z() = config_.z_min;
  hi.z() = config_.z_max;
  origin_ = lo;
  nx_ = static_cast<int>(std::ceil((hi.x() - lo.x()) / r)) + 1;
  ny_ = static_cast<int>(std::ceil((hi.y() - lo.y()) / r)) + 1;
  nz_ = static_cast<int>(std::ceil((hi.z() - lo.z()) / r)) + 1;
  blocked_.assign(static_cast<size_t>(nx_) * ny_ * nz_, 0);

  // Inflation: block every cell within `inflation` of an obstacle voxel.
  const int k = static_cast<int>(std::ceil(config_.inflation / r));
  std::vector<Eigen::Vector3i> ball;
  for (int dz = -k; dz <= k; ++dz) {
    for (int dy = -k; dy <= k; ++dy) {
      for (int dx = -k; dx <= k; ++dx) {
        if (std::sqrt(dx * dx + dy * dy + dz * dz) * r <= config_.inflation + 1e-9) {
          ball.emplace_back(dx, dy, dz);
        }
      }
    }
  }
  // Distance field ("brushfire"): spread outwards from every obstacle voxel inside the grid,
  // each cell remembering which obstacle is nearest. Only needed up to preferred_clearance.
  const float cap = static_cast<float>(std::max(config_.preferred_clearance, config_.inflation));
  distance_.assign(blocked_.size(), cap);
  std::vector<int> nearest(blocked_.size(), -1);
  std::queue<int> frontier;
  for (size_t k = 0; k < obstacles.size(); ++k) {
    int x, y, z;
    if (cell(obstacles[k], x, y, z)) {
      const int i = index(x, y, z);
      const float d = static_cast<float>((center(i) - obstacles[k]).norm());
      if (d < distance_[i]) {
        distance_[i] = d;
        nearest[i] = static_cast<int>(k);
        frontier.push(i);
      }
    }
  }
  while (!frontier.empty()) {
    const int i = frontier.front();
    frontier.pop();
    const int x = i % nx_, y = (i / nx_) % ny_, z = i / (nx_ * ny_);
    for (int dz = -1; dz <= 1; ++dz) {
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          const int nx = x + dx, ny = y + dy, nz = z + dz;
          if (nx < 0 || ny < 0 || nz < 0 || nx >= nx_ || ny >= ny_ || nz >= nz_) {
            continue;
          }
          const int n = index(nx, ny, nz);
          const float d = static_cast<float>((center(n) - obstacles[nearest[i]]).norm());
          if (d < distance_[n] - 1e-4f) {
            distance_[n] = d;
            nearest[n] = nearest[i];
            frontier.push(n);
          }
        }
      }
    }
  }

  // Hard limit: block every cell within `inflation` of an obstacle voxel (including obstacles
  // just outside the grid).
  for (const auto & p : obstacles) {
    const Eigen::Vector3d g = (p - origin_) / r;
    const int cx = static_cast<int>(std::lround(g.x()));
    const int cy = static_cast<int>(std::lround(g.y()));
    const int cz = static_cast<int>(std::lround(g.z()));
    if (cx < -k || cy < -k || cz < -k || cx >= nx_ + k || cy >= ny_ + k || cz >= nz_ + k) {
      continue;
    }
    for (const auto & o : ball) {
      const int x = cx + o.x(), y = cy + o.y(), z = cz + o.z();
      if (x >= 0 && y >= 0 && z >= 0 && x < nx_ && y < ny_ && z < nz_) {
        blocked_[index(x, y, z)] = 1;
      }
    }
  }
}

bool InflatedGrid::cell(const Eigen::Vector3d & p, int & x, int & y, int & z) const
{
  const Eigen::Vector3d g = (p - origin_) / config_.resolution;
  x = static_cast<int>(std::lround(g.x()));
  y = static_cast<int>(std::lround(g.y()));
  z = static_cast<int>(std::lround(g.z()));
  return x >= 0 && y >= 0 && z >= 0 && x < nx_ && y < ny_ && z < nz_;
}

Eigen::Vector3d InflatedGrid::center(int i) const
{
  const int x = i % nx_, y = (i / nx_) % ny_, z = i / (nx_ * ny_);
  return origin_ + config_.resolution * Eigen::Vector3d(x, y, z);
}

float InflatedGrid::clearance(const Eigen::Vector3d & p) const
{
  int x, y, z;
  return cell(p, x, y, z) ? distance_[index(x, y, z)] : 0.0f;
}

float InflatedGrid::penalty(float clearance) const
{
  const double band = config_.preferred_clearance - config_.inflation;
  if (band <= 0 || clearance >= config_.preferred_clearance) {
    return 0.0f;
  }
  const double t = std::min(1.0, (config_.preferred_clearance - clearance) / band);
  return static_cast<float>(t * t);
}

float InflatedGrid::segment_clearance(const Eigen::Vector3d & a, const Eigen::Vector3d & b) const
{
  const double length = (b - a).norm();
  const int steps = std::max(1, static_cast<int>(std::ceil(length / (config_.resolution / 2))));
  float lowest = std::numeric_limits<float>::infinity();
  for (int i = 0; i <= steps; ++i) {
    lowest = std::min(lowest, clearance(a + (b - a) * (static_cast<double>(i) / steps)));
  }
  return lowest;
}

bool InflatedGrid::blocked(const Eigen::Vector3d & p) const
{
  int x, y, z;
  return !cell(p, x, y, z) || blocked_[index(x, y, z)];
}

bool InflatedGrid::segment_free(const Eigen::Vector3d & a, const Eigen::Vector3d & b) const
{
  const double length = (b - a).norm();
  const int steps = std::max(1, static_cast<int>(std::ceil(length / (config_.resolution / 2))));
  for (int i = 0; i <= steps; ++i) {
    if (blocked(a + (b - a) * (static_cast<double>(i) / steps))) {
      return false;
    }
  }
  return true;
}

std::optional<int> InflatedGrid::nearest_free(const Eigen::Vector3d & p) const
{
  // Clamp into the altitude band first (e.g. while still climbing after takeoff).
  Eigen::Vector3d q = p;
  q.z() = std::clamp(q.z(), config_.z_min, config_.z_max);
  int cx, cy, cz;
  if (!cell(q, cx, cy, cz)) {
    return std::nullopt;
  }
  // Search outwards up to 1 m for the closest free cell.
  const int k = static_cast<int>(std::ceil(1.0 / config_.resolution));
  std::optional<int> best;
  int best_d2 = std::numeric_limits<int>::max();
  for (int dz = -k; dz <= k; ++dz) {
    for (int dy = -k; dy <= k; ++dy) {
      for (int dx = -k; dx <= k; ++dx) {
        const int x = cx + dx, y = cy + dy, z = cz + dz;
        const int d2 = dx * dx + dy * dy + dz * dz;
        if (d2 < best_d2 && x >= 0 && y >= 0 && z >= 0 && x < nx_ && y < ny_ && z < nz_ &&
          !blocked_[index(x, y, z)])
        {
          best = index(x, y, z);
          best_d2 = d2;
        }
      }
    }
  }
  return best;
}

std::optional<std::vector<Eigen::Vector3d>> InflatedGrid::plan(
  const Eigen::Vector3d & start, const Eigen::Vector3d & goal) const
{
  const auto s = nearest_free(start);
  int gx, gy, gz;
  if (!s || !cell(goal, gx, gy, gz) || blocked_[index(gx, gy, gz)]) {
    return std::nullopt;
  }
  const int g = index(gx, gy, gz);
  const Eigen::Vector3d goal_center = center(g);

  // A*: always expand the cell with the lowest (cost so far + straight-line estimate to goal).
  // The estimate never overestimates, so the first time the goal is expanded the path is optimal
  // on this grid.
  std::vector<float> cost(blocked_.size(), std::numeric_limits<float>::infinity());
  std::vector<int> parent(blocked_.size(), -1);
  using Entry = std::pair<float, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<>> open;
  const auto heuristic = [&](int i) {return static_cast<float>((center(i) - goal_center).norm());};

  cost[*s] = 0;
  open.emplace(heuristic(*s), *s);
  while (!open.empty()) {
    const auto [f, i] = open.top();
    open.pop();
    if (i == g) {
      break;
    }
    if (f > cost[i] + heuristic(i) + 1e-4f) {
      continue;  // stale entry: this cell was already reached more cheaply
    }
    const int x = i % nx_, y = (i / nx_) % ny_, z = i / (nx_ * ny_);
    for (int dz = -1; dz <= 1; ++dz) {
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          if (!dx && !dy && !dz) {
            continue;
          }
          const int nx = x + dx, ny = y + dy, nz = z + dz;
          if (nx < 0 || ny < 0 || nz < 0 || nx >= nx_ || ny >= ny_ || nz >= nz_) {
            continue;
          }
          const int n = index(nx, ny, nz);
          if (blocked_[n]) {
            continue;
          }
          // Distance, made more expensive close to obstacles. Never cheaper than the plain
          // distance, so the straight-line estimate still never overestimates.
          const float step = static_cast<float>(
            config_.resolution * std::sqrt(dx * dx + dy * dy + dz * dz)) *
            (1.0f + static_cast<float>(config_.clearance_weight) * penalty(distance_[n]));
          if (cost[i] + step < cost[n]) {
            cost[n] = cost[i] + step;
            parent[n] = i;
            open.emplace(cost[n] + heuristic(n), n);
          }
        }
      }
    }
  }
  if (parent[g] < 0 && g != *s) {
    return std::nullopt;
  }

  std::vector<Eigen::Vector3d> path;
  for (int i = g; i >= 0; i = parent[i]) {
    path.push_back(center(i));
  }
  std::reverse(path.begin(), path.end());
  path.front() = start.z() < config_.z_min || blocked(start) ? path.front() : start;
  path.back() = goal;
  return shorten(path);
}

std::vector<Eigen::Vector3d> InflatedGrid::shorten(const std::vector<Eigen::Vector3d> & path) const
{
  // Grid paths zig-zag in 45 degree steps. Replace runs of points with straight lines, but only
  // where the line is collision-free and stays at least as far from obstacles as the A* path
  // it replaces (otherwise shortcuts would pull the path back against the obstacles).
  std::vector<float> along(path.size());
  for (size_t k = 0; k < path.size(); ++k) {
    along[k] = clearance(path[k]);
  }
  const auto shortcut_ok = [&](size_t i, size_t j) {
    if (!segment_free(path[i], path[j])) {
      return false;
    }
    const float original = *std::min_element(along.begin() + i, along.begin() + j + 1);
    return segment_clearance(path[i], path[j]) >= original - 0.05f;
  };
  std::vector<Eigen::Vector3d> out{path.front()};
  size_t i = 0;
  while (i + 1 < path.size()) {
    size_t j = path.size() - 1;
    while (j > i + 1 && !shortcut_ok(i, j)) {
      --j;
    }
    out.push_back(path[j]);
    i = j;
  }
  return out;
}

}  // namespace planning
