// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "spline.hpp"
#include <plan_env/grid_map.h>

namespace ugp {
// GridMap::getInflateOccupancy returns -1 outside the grid. Treat map boundaries
// as closed; unseen voxels inside the map retain EGO's original occupancy policy.
inline BoxFree fromGrid(GridMap &grid) {
  return [&grid](const Vec &lo, const Vec &hi) {
    Eigen::Vector3i a, b;
    const Vec eps = Vec::Constant(1e-8);
    const Vec lower = lo - eps, upper = hi + eps;
    if (!grid.isInMap(lower) || !grid.isInMap(upper)) return false;
    grid.posToIndex(lower, a);
    grid.posToIndex(upper, b);
    for (int x = a.x(); x <= b.x(); ++x)
      for (int y = a.y(); y <= b.y(); ++y)
        for (int z = a.z(); z <= b.z(); ++z) {
          Vec p;
          grid.indexToPos(Eigen::Vector3i(x, y, z), p);
          if (grid.getInflateOccupancy(p) != 0) return false;
        }
    return true;
  };
}
}  // namespace ugp
