// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "spline.hpp"
#include <cmath>
#include <stdexcept>

namespace ugp {
namespace recovery {
struct Solid { Vec lo, hi; };

// The range query uses uninflated solids (including the equivalent union of
// occupied source voxels). It never needs the subsequent, offline minimum.
inline bool bodyClear(const Controls &q, const std::vector<Solid> &solids, double radius = .33) {
  if (!(radius > 0.) || !std::isfinite(radius)) throw std::invalid_argument("Invalid radius");
  const double sq = (radius+1.e-8)*(radius+1.e-8);
  const BoxFree range = [&](const Vec &lo, const Vec &hi) {
    for (const auto &s : solids) {
      const Vec gap = (s.lo-hi).cwiseMax(lo-s.hi).cwiseMax(0.);
      if (gap.squaredNorm() <= sq) return false;
    }
    return true;
  };
  return certify(q, range, 0., 14);
}

// Conservative alternative when only the inflated GridMap is available.
// Use the known applied voxel widths, e.g. (2,2,1)*resolution. The sum
// of the two boxes contains the radius-r ball at every point of a solid.
inline bool bodyClearInflated(const Controls &q, const BoxFree &free, const Vec &inflation,
                              double radius = .33) {
  if (!free || !(radius > 0.) || !std::isfinite(radius) || !inflation.allFinite() ||
      (inflation.array() < 0.).any()) throw std::invalid_argument("Invalid inflation");
  const Vec extra = (Vec::Constant(radius)-inflation).cwiseMax(0.);
  return certify(q, [&](const Vec &lo, const Vec &hi) { return free(lo-extra, hi+extra); }, 0., 10);
}
}  // namespace recovery
}  // namespace ugp
