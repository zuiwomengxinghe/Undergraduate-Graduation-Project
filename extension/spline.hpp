// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include <Eigen/Core>
#include <functional>
#include <vector>

namespace ugp {
using Vec = Eigen::Vector3d;
using Controls = Eigen::Matrix<double, 3, Eigen::Dynamic>;
// Return true only if the entire closed axis-aligned box [lo, hi] is free.
using BoxFree = std::function<bool(const Vec &lo, const Vec &hi)>;

struct Params {
  double weight = 0.01;       // selected on the independent pilot set
  double max_shift = 0.30;    // m, a convex-hull bound on curve displacement
  double speed = 2.0;         // m/s
  double acceleration = 3.0;  // m/s^2
  int max_halvings = 5;
  bool keep_band = true;
  bool constrained = true;
  double protected_pad = 0.23; // m beyond the existing voxel inflation
};

struct Bounds {
  double jerk_integral = 0.0, peak_jerk = 0.0;
  double speed = 0.0, acceleration = 0.0;
  double speed_axis = 0.0, acceleration_axis = 0.0;
};

struct Result {
  Controls q;
  double band = -1.0, alpha = 0.0, shift = 0.0;
  int trials = 0;
  const char *status = "unchanged";
};

// Uniform, non-clamped cubic splines as represented by EGO-Planner (columns = control points).
Bounds bounds(const Controls &q, double h);
Controls direction(const Controls &q, double weight);
Controls constrainedDirection(const Controls &q, double h, const Params &p,
                              const std::vector<bool> &fixed);
bool certify(const Controls &q, const BoxFree &free, double pad = 0.0, int depth = 8);
double clearanceBand(const Controls &q, const BoxFree &free);
Result refine(const Controls &q, double h, const BoxFree &free, const Params &p);
}  // namespace ugp
