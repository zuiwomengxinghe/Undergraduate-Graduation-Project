// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "planner.hpp"
#include <cmath>
#include <stdexcept>

namespace ugp {
namespace recovery {
// Exact union of occupied cells for extension/benchmark.cpp's aligned boxes.
// The cell with index i has faces at i*resolution and (i+1)*resolution.
struct Scene {
  struct Box { Vec lo, hi; };
  Problem p;
  std::vector<Box> boxes;

  void addBox(const Vec &lo, const Vec &hi) {
    if (!lo.allFinite() || !hi.allFinite() || (lo.array() >= hi.array()).any())
      throw std::invalid_argument("Invalid box");
    const Vec first = (lo*10.).array().round(), last = (hi*10.).array().round();
    if ((lo-.1*first).norm() > 1.e-8 || (hi-.1*last).norm() > 1.e-8)
      throw std::invalid_argument("Expected boxes on 0.1 m lattice");
    const Vec cells(2., 2., 1.);
    boxes.push_back({.1*(first-cells), .1*(last+cells)});
  }

  bool free(const Vec &lo, const Vec &hi) const {
    constexpr double eps = 1.e-8;
    if ((lo.array() <= p.lower.array()+.0001+eps).any() ||
        (hi.array() >= p.upper.array()-.0001-eps).any()) return false;
    for (const auto &b : boxes)
      if ((hi.array()+eps >= b.lo.array()).all() && (lo.array()-eps <= b.hi.array()).all())
        return false;
    return true;
  }
};
}  // namespace recovery
}  // namespace ugp
