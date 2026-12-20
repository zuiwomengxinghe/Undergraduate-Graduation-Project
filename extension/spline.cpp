// SPDX-License-Identifier: GPL-3.0-only
#include "spline.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace ugp {
namespace {
using Cubic = Eigen::Matrix<double, 3, 4>;

Controls diff(const Controls &x) {
  return x.rightCols(x.cols() - 1) - x.leftCols(x.cols() - 1);
}

double maxNorm(const Controls &x) {
  return x.colwise().norm().maxCoeff();
}

// Each cubic segment lies inside the convex hull of its four Bezier controls.
// A box that cannot be certified is subdivided, never accepted on sparse samples.
bool clearBezier(const Cubic &b, const BoxFree &free, double pad, int depth) {
  const Vec lo = b.rowwise().minCoeff().array() - pad;
  const Vec hi = b.rowwise().maxCoeff().array() + pad;
  if (free(lo, hi)) return true;
  if (depth == 0) return false;
  const Vec a = (b.col(0) + b.col(1)) * 0.5;
  const Vec m = (b.col(1) + b.col(2)) * 0.5;
  const Vec c = (b.col(2) + b.col(3)) * 0.5;
  const Vec u = (a + m) * 0.5, v = (m + c) * 0.5, center = (u + v) * 0.5;
  Cubic left, right;
  left << b.col(0), a, u, center;
  right << center, v, c, b.col(3);
  return clearBezier(left, free, pad, depth - 1) &&
         clearBezier(right, free, pad, depth - 1);
}

bool notWorse(double x, double x0, double limit) {
  return x <= std::max(x0, limit) + 1e-9;
}
}  // namespace

Bounds bounds(const Controls &q, double h) {
  if (q.cols() < 4 || !q.allFinite() || !(h > 0.0) || !std::isfinite(h))
    throw std::invalid_argument("Invalid cubic B-spline");
  const Controls v = diff(q) / h, a = diff(v) / h, j = diff(a) / h;
  Bounds b;
  b.jerk_integral = h * j.squaredNorm();
  b.peak_jerk = maxNorm(j);
  b.speed = maxNorm(v);
  b.acceleration = maxNorm(a);
  b.speed_axis = v.cwiseAbs().maxCoeff();
  b.acceleration_axis = a.cwiseAbs().maxCoeff();
  return b;
}

Controls direction(const Controls &q, double weight) {
  if (!(weight > 0) || !std::isfinite(weight) || !q.allFinite())
    throw std::invalid_argument("Invalid regularization or controls");
  const int n = static_cast<int>(q.cols()), k = n - 6;
  Controls d = Controls::Zero(3, n);
  if (k <= 0) return d;
  // D contains one [-1, 3, -3, 1] stencil per knot span. E selects only
  // interior controls. Solve ((DE)'DE + w I) X = -(DE)' DQ for x,y,z together.
  Eigen::MatrixXd de = Eigen::MatrixXd::Zero(n - 3, k);
  for (int i = 0; i < k; ++i) de.block<4, 1>(i, i) << 1., -3., 3., -1.;
  Eigen::MatrixXd lhs = de.transpose() * de;
  lhs.diagonal().array() += weight;
  const Eigen::MatrixXd rhs = -de.transpose() * diff(diff(diff(q))).transpose();
  Eigen::LDLT<Eigen::MatrixXd> ldlt(lhs);
  if (ldlt.info() != Eigen::Success || !ldlt.isPositive())
    throw std::runtime_error("Non-positive spline system");
  d.middleCols(3, k) = ldlt.solve(rhs).transpose();
  return d;
}

bool certify(const Controls &q, const BoxFree &free, double pad, int depth) {
  if (q.cols() < 4 || !q.allFinite() || !free || !(pad >= 0) ||
      !std::isfinite(pad) || depth < 0 || depth > 16) return false;
  for (int i = 0; i + 3 < q.cols(); ++i) {
    Cubic b;
    b.col(0) = (q.col(i) + 4 * q.col(i+1) + q.col(i+2)) / 6.;
    b.col(1) = (2 * q.col(i+1) + q.col(i+2)) / 3.;
    b.col(2) = (q.col(i+1) + 2 * q.col(i+2)) / 3.;
    b.col(3) = (q.col(i+1) + 4 * q.col(i+2) + q.col(i+3)) / 6.;
    if (!clearBezier(b, free, pad, depth)) return false;
  }
  return true;
}

double clearanceBand(const Controls &q, const BoxFree &free) {
  // Lower bounds in the L-infinity metric, measured from already inflated voxels.
  constexpr double levels[] = {0., 0.05, 0.10, 0.13, 0.18, 0.23, 0.28, 0.33};
  int low = -1, high = 8;
  while (low + 1 < high) {
    const int mid = (low + high) / 2;
    if (certify(q, free, levels[mid])) low = mid;
    else high = mid;
  }
  return low < 0 ? -1. : levels[low];
}

Result refine(const Controls &q, double h, const BoxFree &free, const Params &p) {
  Result out;
  out.q = q;
  if (!(p.max_shift > 0 && p.speed > 0 && p.acceleration > 0 &&
        p.protected_pad >= 0 && p.weight > 0) ||
      !std::isfinite(p.max_shift + p.speed + p.acceleration + p.protected_pad + p.weight) ||
      p.max_halvings < 0 || p.max_halvings > 20)
    throw std::invalid_argument("Invalid smoothing limits");
  const Bounds old = bounds(q, h);
  if (q.cols() <= 6 || old.jerk_integral < 1e-12) {
    out.status = "no_freedom";
    return out;
  }
  out.band = p.keep_band ? clearanceBand(q, free) : (certify(q, free) ? 0.0 : -1.0);
  if (out.band < 0) {
    // The caller (EGO's FSM) retains responsibility for checking its original plan.
    out.status = "uncertified_input";
    return out;
  }
  std::vector<bool> fixed(q.cols(), false);
  const double pad = p.constrained ? std::max(out.band, p.protected_pad) : out.band;
  // Each span depends on exactly four controls. Keep an original close pass
  // bit-identical; only permit changes on spans with room for the protected pad.
  if (pad > out.band)
    for (int i = 0; i + 3 < q.cols(); ++i)
      if (!certify(q.middleCols(i,4), free, pad))
        for (int k = i; k < i+4; ++k) fixed[k] = true;
  const Controls d = p.constrained ? constrainedDirection(q, h, p, fixed) : direction(q, p.weight);
  const double gap = maxNorm(d);
  if (!d.allFinite() || gap < 1e-10) return out;
  double alpha = std::min(1.0, p.max_shift / gap);
  for (int i = 0; i <= p.max_halvings; ++i, alpha *= 0.5) {
    ++out.trials;
    const Controls candidate = q + alpha * d;
    const Bounds b = bounds(candidate, h);
    if (!(b.jerk_integral < old.jerk_integral * (1.0 - 1e-6)) ||
        !notWorse(b.peak_jerk, old.peak_jerk, 0.0)) {
      out.status = "jerk_guard";
      continue;
    }
    if (!notWorse(b.speed, old.speed, p.speed) ||
        !notWorse(b.speed_axis, old.speed_axis, p.speed) ||
        !notWorse(b.acceleration, old.acceleration, p.acceleration) ||
        !notWorse(b.acceleration_axis, old.acceleration_axis, p.acceleration)) {
      out.status = "dynamic_guard";
      continue;
    }
    bool feasible = true;
    for (int k = 0; k + 3 < q.cols(); ++k) {
      if (candidate.middleCols(k,4) == q.middleCols(k,4)) continue;
      if (!certify(candidate.middleCols(k,4), free, pad)) {
        feasible = false;
        break;
      }
    }
    if (!feasible) {
      out.status = "voxel_guard";
      continue;
    }
    out.q = candidate;
    out.alpha = alpha;
    out.shift = alpha * gap;
    out.status = "accepted";
    return out;
  }
  return out;
}
}  // namespace ugp
