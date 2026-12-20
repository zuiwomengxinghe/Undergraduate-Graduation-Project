// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "grid.hpp"
#include <bspline_opt/uniform_bspline.h>
#include <chrono>
#include <ros/ros.h>

namespace ugp {
inline void applyOnline(ego_planner::UniformBspline &pos, GridMap &map,
                        double vmax, double amax) {
  using Clock = std::chrono::steady_clock;
  const auto start = Clock::now();
  try {
    Params p;
    // Fixed for one node process. Used only by the additional sensitivity runs.
    static const double pad = ros::param::param<double>("~ugp/protected_padding", p.protected_pad);
    p.protected_pad = pad;
    p.speed = vmax;
    p.acceleration = amax;
    const double h = pos.getInterval();
    const Controls base = pos.getControlPoint();
    const auto res = refine(base, h, fromGrid(map), p);
    if (res.alpha > 0) pos = ego_planner::UniformBspline(res.q, 3, h);
    double us = std::chrono::duration<double, std::micro>(Clock::now() - start).count();
    ROS_INFO("[smooth] status=%s alpha=%.6g band=%.2f before=%.9g after=%.9g us=%.3f pad=%.3f",
             res.status, res.alpha, res.band, bounds(base, h).jerk_integral,
             bounds(res.q, h).jerk_integral, us, p.protected_pad);
  } catch (const std::exception &e) {
    ROS_WARN("[smooth] keeping the original spline: %s", e.what());
  }
}
}  // namespace ugp
