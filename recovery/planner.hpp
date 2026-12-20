// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "spline.hpp"
#include <string>

// The search and time allocation use only an occupancy callback. A ROS caller
// can pass ugp::fromGrid(grid) and construct UniformBspline(out.q, 3, out.h).
namespace ugp {
namespace recovery {
struct Problem {
  Vec start = Vec::Zero(), velocity = Vec::Zero(), goal = Vec::Zero();
  Vec lower = Vec(-10., -6., 0.), upper = Vec(10., 6., 4.);
  double max_speed = 2., max_acc = 3., max_jerk = 15.;
  double protection = .23;  // extra L-infinity clearance BEYOND voxel inflation
};

struct Plan {
  std::string status;
  Controls q;
  double h = 0., pitch = 0., route_pad = 0., weight = 0.;
  int expanded = 0, searches = 0, fits = 0;
  std::vector<Vec> waypoints;
};

// Start acceleration, goal velocity and goal acceleration are zero. Only
// invoke when upstream returned no plan, or its whole-curve test failed.
Plan solve(const Problem &problem, const BoxFree &free);
}  // namespace recovery
}  // namespace ugp
