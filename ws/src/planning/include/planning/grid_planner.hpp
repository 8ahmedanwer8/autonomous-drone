// A 3D voxel grid of where the drone may fly, and A* search through it.
#pragma once

#include <optional>
#include <vector>

#include <Eigen/Core>

namespace planning
{

struct GridConfig
{
  double resolution = 0.2;  // m per cell
  double inflation = 0.6;   // m kept clear around obstacles (drone radius + safety margin)
  double z_min = 0.8;       // m, altitude band the planner may use
  double z_max = 4.0;
  double margin = 8.0;      // m of room around start and goal for detours
  // Soft clearance: where there is room, paths keep about this far from obstacles.
  // Cells closer than this (but outside `inflation`) cost up to (1 + clearance_weight) times more.
  double preferred_clearance = 1.4;  // m
  double clearance_weight = 4.0;
};

class InflatedGrid
{
public:
  // Covers the box around `start` and `goal`. Unknown space counts as free: the map only
  // contains what the camera has seen, so the drone replans as it discovers more.
  InflatedGrid(
    const GridConfig & config, const std::vector<Eigen::Vector3d> & obstacles,
    const Eigen::Vector3d & start, const Eigen::Vector3d & goal);

  // Outside the grid counts as blocked.
  bool blocked(const Eigen::Vector3d & p) const;
  bool segment_free(const Eigen::Vector3d & a, const Eigen::Vector3d & b) const;

  // Shortest collision-free path from start to goal, already shortened.
  // Empty if there is none. Start may be moved slightly if it lies inside inflation.
  std::optional<std::vector<Eigen::Vector3d>> plan(
    const Eigen::Vector3d & start, const Eigen::Vector3d & goal) const;

private:
  int index(int x, int y, int z) const {return (z * ny_ + y) * nx_ + x;}
  float clearance(const Eigen::Vector3d & p) const;   // m to the nearest obstacle (capped)
  float penalty(float clearance) const;               // 0 (far) .. 1 (at the inflation edge)
  float segment_clearance(const Eigen::Vector3d & a, const Eigen::Vector3d & b) const;
  bool cell(const Eigen::Vector3d & p, int & x, int & y, int & z) const;
  Eigen::Vector3d center(int i) const;
  std::optional<int> nearest_free(const Eigen::Vector3d & p) const;
  std::vector<Eigen::Vector3d> shorten(const std::vector<Eigen::Vector3d> & path) const;

  GridConfig config_;
  Eigen::Vector3d origin_;
  int nx_, ny_, nz_;
  std::vector<uint8_t> blocked_;
  std::vector<float> distance_;  // per cell, m to the nearest obstacle voxel (capped)
};

}  // namespace planning
