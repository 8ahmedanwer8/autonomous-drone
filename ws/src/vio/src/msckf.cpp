#include "vio/msckf.hpp"
#include "vio/imu_integrator.hpp"

#include <algorithm>
#include <cmath>
#include <set>

#include <Eigen/Cholesky>
#include <Eigen/QR>

namespace vio
{
namespace
{
Eigen::Matrix3d skew(const Eigen::Vector3d & v)
{
  Eigen::Matrix3d m;
  m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
  return m;
}

Eigen::Matrix3d exp_so3(const Eigen::Vector3d & w)
{
  const double angle = w.norm();
  if (angle < 1e-12) {
    return Eigen::Matrix3d::Identity() + skew(w);
  }
  return Eigen::AngleAxisd(angle, w / angle).toRotationMatrix();
}

// 95% point of the chi-square distribution with k degrees of freedom (Wilson-Hilferty).
double chi2_95(int k)
{
  const double a = 2.0 / (9.0 * k);
  return k * std::pow(1.0 - a + 1.6449 * std::sqrt(a), 3);
}

// Remove rows and columns [start, start + n) from a square matrix.
void remove_block(Eigen::MatrixXd & P, int start, int n)
{
  const int size = static_cast<int>(P.rows()), tail = size - start - n;
  Eigen::MatrixXd out(size - n, size - n);
  out.topLeftCorner(start, start) = P.topLeftCorner(start, start);
  out.topRightCorner(start, tail) = P.topRightCorner(start, tail);
  out.bottomLeftCorner(tail, start) = P.bottomLeftCorner(tail, start);
  out.bottomRightCorner(tail, tail) = P.bottomRightCorner(tail, tail);
  P = out;
}
}  // namespace

Msckf::Msckf(const Camera & left, const Camera & right, const MsckfParams & params)
: left_(left), right_(right), params_(params)
{
  R_bc_[0] = left.T_BS.rotation();
  p_bc_[0] = left.T_BS.translation();
  R_bc_[1] = right.T_BS.rotation();
  p_bc_[1] = right.T_BS.translation();
}

void Msckf::initialize(int64_t t, const Eigen::Vector3d & p, const Eigen::Quaterniond & q,
  const Eigen::Vector3d & v, const Eigen::Vector3d & gyro_bias)
{
  t_ = t;
  p_ = p;
  R_ = q.normalized().toRotationMatrix();
  v_ = v;
  bg_ = gyro_bias;
  ba_.setZero();
  P_ = Eigen::MatrixXd::Zero(15, 15);
  P_.block<3, 3>(0, 0).diagonal().setConstant(std::pow(0.01, 2));   // attitude, rad
  P_.block<3, 3>(3, 3).diagonal().setConstant(std::pow(0.05, 2));   // velocity, m/s
  P_.block<3, 3>(6, 6).diagonal().setConstant(std::pow(0.001, 2));  // position, m
  P_.block<3, 3>(9, 9).diagonal().setConstant(std::pow(0.02, 2));   // gyro bias, rad/s
  P_.block<3, 3>(12, 12).diagonal().setConstant(std::pow(0.5, 2));  // accel bias, m/s^2 (EuRoC: up to ~0.55)
  clones_.clear();
  tracks_.clear();
}

void Msckf::propagate(const ImuSample & a, const ImuSample & b)
{
  const double dt = (b.t - a.t) * 1e-9;
  if (dt <= 0) {
    return;
  }
  const Eigen::Vector3d w = 0.5 * (a.gyro + b.gyro) - bg_;
  const Eigen::Vector3d acc = 0.5 * (a.accel + b.accel) - ba_;

  // Error-state dynamics F and noise input G (continuous time), at the start of the step.
  Eigen::Matrix<double, 15, 15> F = Eigen::Matrix<double, 15, 15>::Zero();
  F.block<3, 3>(0, 0) = -skew(w);
  F.block<3, 3>(0, 9) = -Eigen::Matrix3d::Identity();
  F.block<3, 3>(3, 0) = -R_ * skew(acc);
  F.block<3, 3>(3, 12) = -R_;
  F.block<3, 3>(6, 3) = Eigen::Matrix3d::Identity();
  Eigen::Matrix<double, 15, 12> G = Eigen::Matrix<double, 15, 12>::Zero();
  G.block<3, 3>(0, 0) = -Eigen::Matrix3d::Identity();
  G.block<3, 3>(3, 3) = -R_;
  G.block<3, 3>(9, 6) = Eigen::Matrix3d::Identity();
  G.block<3, 3>(12, 9) = Eigen::Matrix3d::Identity();
  Eigen::Matrix<double, 12, 12> Qc = Eigen::Matrix<double, 12, 12>::Zero();
  Qc.diagonal() << Eigen::Vector3d::Constant(std::pow(params_.gyro_noise, 2)),
    Eigen::Vector3d::Constant(std::pow(params_.accel_noise, 2)),
    Eigen::Vector3d::Constant(std::pow(params_.gyro_bias_noise, 2)),
    Eigen::Vector3d::Constant(std::pow(params_.accel_bias_noise, 2));

  // Discrete transition (second-order series) and noise.
  const Eigen::Matrix<double, 15, 15> Fdt = F * dt;
  const Eigen::Matrix<double, 15, 15> Phi =
    Eigen::Matrix<double, 15, 15>::Identity() + Fdt + 0.5 * Fdt * Fdt;
  const Eigen::Matrix<double, 15, 15> Q = Phi * G * Qc * G.transpose() * Phi.transpose() * dt;

  // Nominal state: same midpoint integration as dead reckoning.
  ImuState s{p_, v_, Eigen::Quaterniond(R_), bg_, ba_};
  vio::propagate(s, a, b);
  p_ = s.p;
  v_ = s.v;
  R_ = s.q.toRotationMatrix();
  t_ = b.t;

  // Covariance: the IMU block moves; IMU-clone correlations are carried along.
  const int n = static_cast<int>(P_.rows());
  P_.topLeftCorner<15, 15>() = Phi * P_.topLeftCorner<15, 15>() * Phi.transpose() + Q;
  if (n > 15) {
    P_.topRightCorner(15, n - 15) = Phi * P_.topRightCorner(15, n - 15);
    P_.bottomLeftCorner(n - 15, 15) = P_.topRightCorner(15, n - 15).transpose();
  }
  P_ = 0.5 * (P_ + P_.transpose());
}

void Msckf::augment()
{
  // New clone = current IMU attitude and position, so its error is a copy of those errors.
  const int n = static_cast<int>(P_.rows());
  Eigen::MatrixXd J = Eigen::MatrixXd::Zero(6, n);
  J.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity();
  J.block<3, 3>(3, 6) = Eigen::Matrix3d::Identity();
  Eigen::MatrixXd P(n + 6, n + 6);
  P.topLeftCorner(n, n) = P_;
  P.topRightCorner(n, 6) = P_ * J.transpose();
  P.bottomLeftCorner(6, n) = J * P_;
  P.bottomRightCorner(6, 6) = J * P_ * J.transpose();
  P_ = P;
  clones_.push_back({next_clone_id_++, t_, R_, p_});
}

int Msckf::clone_index(uint64_t id) const
{
  for (size_t i = 0; i < clones_.size(); ++i) {
    if (clones_[i].id == id) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

bool Msckf::triangulate(const std::vector<FeatureObs> & obs, Eigen::Vector3d & point)
{
  // Every (clone, camera) view of the feature: camera pose in the world, measured direction.
  struct View
  {
    Eigen::Matrix3d R_cw;
    Eigen::Vector3d p_wc;
    Eigen::Vector2d z;
  };
  std::vector<View> views;
  for (const auto & o : obs) {
    const int i = clone_index(o.clone_id);
    if (i < 0) {
      continue;
    }
    const auto & c = clones_[i];
    for (int k = 0; k < (o.has_right ? 2 : 1); ++k) {
      const Eigen::Matrix3d R_wc = c.R * R_bc_[k];
      views.push_back({R_wc.transpose(), c.p + c.R * p_bc_[k], k == 0 ? o.left : o.right});
    }
  }
  if (views.size() < 3) {
    ++stats.few_views;
    return false;
  }

  // Linear estimate: each view says the point lies on a ray (two linear equations).
  Eigen::MatrixXd A(2 * views.size(), 3);
  Eigen::VectorXd b(2 * views.size());
  for (size_t i = 0; i < views.size(); ++i) {
    const auto & v = views[i];
    const Eigen::RowVector3d r1 = Eigen::RowVector3d(1, 0, -v.z.x()) * v.R_cw;
    const Eigen::RowVector3d r2 = Eigen::RowVector3d(0, 1, -v.z.y()) * v.R_cw;
    A.row(2 * i) = r1;
    A.row(2 * i + 1) = r2;
    b(2 * i) = r1 * v.p_wc;
    b(2 * i + 1) = r2 * v.p_wc;
  }
  point = A.colPivHouseholderQr().solve(b);

  // Refine by minimising reprojection error (Gauss-Newton).
  for (int iter = 0; iter < 10; ++iter) {
    Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
    Eigen::Vector3d g = Eigen::Vector3d::Zero();
    for (const auto & v : views) {
      const Eigen::Vector3d pc = v.R_cw * (point - v.p_wc);
      if (pc.z() < 0.05) {
        ++stats.behind_camera;
        return false;
      }
      Eigen::Matrix<double, 2, 3> Jh;
      Jh << 1 / pc.z(), 0, -pc.x() / (pc.z() * pc.z()), 0, 1 / pc.z(), -pc.y() / (pc.z() * pc.z());
      const Eigen::Matrix<double, 2, 3> J = Jh * v.R_cw;
      const Eigen::Vector2d r = v.z - pc.head<2>() / pc.z();
      H += J.transpose() * J;
      g += J.transpose() * r;
    }
    const Eigen::Vector3d step = H.ldlt().solve(g);
    point += step;
    if (step.norm() < 1e-6) {
      break;
    }
  }

  // Sanity checks: in front of every camera, within a plausible range, and consistent.
  double worst = 0;
  for (const auto & v : views) {
    const Eigen::Vector3d pc = v.R_cw * (point - v.p_wc);
    if (pc.z() < 0.1 || pc.z() > 40.0) {
      ++stats.bad_range;
      return false;
    }
    worst = std::max(worst, (v.z - pc.head<2>() / pc.z()).norm() * left_.fu);
  }
  stats.reprojection_px_sum += worst;
  ++stats.reprojection_count;
  // Only gross mismatches are rejected here. Whether a feature fits is judged by the chi-square
  // test against the filter's own uncertainty: a fixed pixel limit would throw away exactly the
  // measurements needed to correct drift.
  if (worst >= 50.0) {
    ++stats.bad_reprojection;
    return false;
  }
  return true;
}

bool Msckf::feature_jacobian(const std::vector<FeatureObs> & obs, Eigen::VectorXd & r, Eigen::MatrixXd & H)
{
  Eigen::Vector3d pf;
  if (!triangulate(obs, pf)) {
    return false;
  }
  const int n = static_cast<int>(P_.rows());
  std::vector<Eigen::Vector2d> residuals;
  std::vector<Eigen::Matrix<double, 2, 6>> pose_jacobians;
  std::vector<int> pose_columns;
  std::vector<Eigen::Matrix<double, 2, 3>> point_jacobians;
  for (const auto & o : obs) {
    const int i = clone_index(o.clone_id);
    if (i < 0) {
      continue;
    }
    const auto & c = clones_[i];
    const Eigen::Vector3d d = pf - c.p;
    for (int k = 0; k < (o.has_right ? 2 : 1); ++k) {
      // Point in the camera: p_c = R_bc^T (R_wb^T (p_f - p_wb) - p_bc)
      const Eigen::Vector3d pb = c.R.transpose() * d;
      const Eigen::Vector3d pc = R_bc_[k].transpose() * (pb - p_bc_[k]);
      Eigen::Matrix<double, 2, 3> Jh;
      Jh << 1 / pc.z(), 0, -pc.x() / (pc.z() * pc.z()), 0, 1 / pc.z(), -pc.y() / (pc.z() * pc.z());
      Eigen::Matrix<double, 2, 6> Hx;
      Hx.leftCols<3>() = Jh * R_bc_[k].transpose() * skew(pb);                 // w.r.t. clone attitude
      Hx.rightCols<3>() = -Jh * R_bc_[k].transpose() * c.R.transpose();        // w.r.t. clone position
      residuals.push_back((k == 0 ? o.left : o.right) - pc.head<2>() / pc.z());
      pose_jacobians.push_back(Hx);
      pose_columns.push_back(15 + 6 * i);
      point_jacobians.push_back(Jh * R_bc_[k].transpose() * c.R.transpose());  // w.r.t. feature
    }
  }
  const int m = static_cast<int>(residuals.size());
  Eigen::VectorXd rf(2 * m);
  Eigen::MatrixXd Hxf = Eigen::MatrixXd::Zero(2 * m, n), Hf(2 * m, 3);
  for (int j = 0; j < m; ++j) {
    rf.segment<2>(2 * j) = residuals[j];
    Hxf.block<2, 6>(2 * j, pose_columns[j]) = pose_jacobians[j];
    Hf.block<2, 3>(2 * j, 0) = point_jacobians[j];
  }

  // Null-space projection: multiply by the part of Q (from QR of Hf) orthogonal to Hf's columns.
  // What remains depends only on the poses, not on the (unknown) feature position error.
  Eigen::HouseholderQR<Eigen::MatrixXd> qr(Hf);
  const Eigen::MatrixXd Qt = qr.householderQ().transpose();
  r = (Qt * rf).tail(2 * m - 3);
  H = (Qt * Hxf).bottomRows(2 * m - 3);

  // Chi-square test: reject features whose residual is too large for the current uncertainty.
  // H is zero except in the columns of the clones that saw the feature, so only those columns
  // (and that block of P) are needed.
  std::vector<int> cols;
  for (int c0 : std::set<int>(pose_columns.begin(), pose_columns.end())) {
    for (int j = 0; j < 6; ++j) {
      cols.push_back(c0 + j);
    }
  }
  const int nc = static_cast<int>(cols.size());
  Eigen::MatrixXd Hs(H.rows(), nc), Ps(nc, nc);
  for (int a = 0; a < nc; ++a) {
    Hs.col(a) = H.col(cols[a]);
    for (int b = 0; b < nc; ++b) {
      Ps(a, b) = P_(cols[a], cols[b]);
    }
  }
  const double sigma = params_.pixel_noise / left_.fu;
  const Eigen::MatrixXd S = Hs * Ps * Hs.transpose() +
    sigma * sigma * Eigen::MatrixXd::Identity(H.rows(), H.rows());
  const double gamma = r.dot(S.ldlt().solve(r));
  if (gamma >= chi2_95(static_cast<int>(r.size()))) {
    ++stats.chi2;
    return false;
  }
  return true;
}

void Msckf::update(const std::vector<std::vector<FeatureObs>> & tracks)
{
  std::vector<Eigen::VectorXd> rs;
  std::vector<Eigen::MatrixXd> Hs;
  int rows = 0;
  for (const auto & obs : tracks) {
    Eigen::VectorXd r;
    Eigen::MatrixXd H;
    if (feature_jacobian(obs, r, H)) {
      rs.push_back(r);
      Hs.push_back(H);
      rows += static_cast<int>(r.size());
      ++stats.features_used;
    } else {
      ++stats.features_rejected;
    }
  }
  if (rows == 0) {
    return;
  }
  const int n = static_cast<int>(P_.rows());
  Eigen::VectorXd r(rows);
  Eigen::MatrixXd H(rows, n);
  for (int i = 0, at = 0; i < static_cast<int>(rs.size()); at += static_cast<int>(rs[i].size()), ++i) {
    r.segment(at, rs[i].size()) = rs[i];
    H.middleRows(at, Hs[i].rows()) = Hs[i];
  }
  // With many features there are more rows than states: compress with a thin QR first.
  if (rows > n) {
    Eigen::HouseholderQR<Eigen::MatrixXd> qr(H);
    const Eigen::MatrixXd Q1 = qr.householderQ() * Eigen::MatrixXd::Identity(rows, n);
    r = Q1.transpose() * r;
    H = qr.matrixQR().topRows(n).triangularView<Eigen::Upper>();
  }

  // Standard EKF update, with the Joseph form for a numerically safe covariance.
  const double sigma = params_.pixel_noise / left_.fu;
  const Eigen::MatrixXd Rn = sigma * sigma * Eigen::MatrixXd::Identity(H.rows(), H.rows());
  const Eigen::MatrixXd S = H * P_ * H.transpose() + Rn;
  const Eigen::MatrixXd K = S.ldlt().solve(H * P_).transpose();
  const Eigen::MatrixXd IKH = Eigen::MatrixXd::Identity(n, n) - K * H;
  P_ = IKH * P_ * IKH.transpose() + K * Rn * K.transpose();
  P_ = 0.5 * (P_ + P_.transpose());
  apply_correction(K * r);
  ++stats.updates;
}

void Msckf::apply_correction(const Eigen::VectorXd & dx)
{
  R_ = R_ * exp_so3(dx.segment<3>(0));
  v_ += dx.segment<3>(3);
  p_ += dx.segment<3>(6);
  bg_ += dx.segment<3>(9);
  ba_ += dx.segment<3>(12);
  for (size_t i = 0; i < clones_.size(); ++i) {
    clones_[i].R = clones_[i].R * exp_so3(dx.segment<3>(15 + 6 * i));
    clones_[i].p += dx.segment<3>(18 + 6 * i);
  }
}

void Msckf::remove_oldest_clone()
{
  const uint64_t oldest = clones_.front().id;
  // Use every feature the oldest clone saw (if seen often enough), then forget it.
  std::vector<std::vector<FeatureObs>> used;
  for (auto it = tracks_.begin(); it != tracks_.end();) {
    const bool seen = std::any_of(it->second.begin(), it->second.end(),
        [&](const FeatureObs & o) {return o.clone_id == oldest;});
    if (seen && static_cast<int>(it->second.size()) >= params_.min_track) {
      used.push_back(it->second);
      it = tracks_.erase(it);
    } else {
      if (seen) {
        auto & obs = it->second;
        obs.erase(std::remove_if(obs.begin(), obs.end(),
          [&](const FeatureObs & o) {return o.clone_id == oldest;}), obs.end());
      }
      it = it->second.empty() ? tracks_.erase(it) : std::next(it);
    }
  }
  update(used);
  remove_block(P_, 15, 6);
  clones_.erase(clones_.begin());
}

void Msckf::process_frame(int64_t t, const std::vector<Observation> & features)
{
  augment();
  if (debug_clone_hook) {
    debug_clone_hook(t);
  }
  const uint64_t current = clones_.back().id;

  // Record this frame's observations; tracks not seen this frame have ended.
  std::set<uint64_t> seen;
  for (const auto & f : features) {
    tracks_[f.id].push_back({current, f.left, f.has_right, f.right});
    seen.insert(f.id);
  }
  std::vector<std::vector<FeatureObs>> ended;
  for (auto it = tracks_.begin(); it != tracks_.end();) {
    const int length = static_cast<int>(it->second.size());
    if (!seen.count(it->first)) {
      if (length >= params_.min_track) {
        ended.push_back(it->second);
      }
      it = tracks_.erase(it);
    } else if (length >= params_.max_track) {
      // Long enough: use it now, and keep tracking it from this frame as a fresh track.
      ended.push_back(it->second);
      it->second = {it->second.back()};
      ++it;
    } else {
      ++it;
    }
  }
  update(ended);

  if (static_cast<int>(clones_.size()) > params_.max_clones) {
    remove_oldest_clone();
  }
}

}  // namespace vio
