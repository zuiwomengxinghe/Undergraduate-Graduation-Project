// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "grid.hpp"
#include <stdexcept>

namespace ugp {
namespace recovery {
// Optional adapter for repeated queries on a frozen ROS occupancy grid.
// A summed-volume table turns each axis-aligned range query into 8 reads.
// Construct between map updates, and refresh after the occupancy changes.
class GridSnapshot {
  using Index = Eigen::Vector3i;
  Vec origin_, upper_;
  double cell_;
  Index dims_;
  std::vector<int> sums_;

  int address(int x, int y, int z) const {
    return (x*(dims_.y()+1) + y)*(dims_.z()+1) + z;
  }
  int sum(int x, int y, int z) const { return sums_[address(x,y,z)]; }

 public:
  explicit GridSnapshot(GridMap &grid) {
    Vec size;
    grid.getRegion(origin_, size);
    cell_ = grid.getResolution();
    upper_ = origin_ + size;
    if (!(cell_ > 0.) || !size.allFinite() || (size.array() <= 0.).any() ||
        ((size/cell_).array().ceil()+1.).prod() > 100000000.)
      throw std::invalid_argument("Invalid or excessively large GridMap");
    dims_ = (size/cell_).array().ceil().cast<int>();
    sums_.resize((dims_.array()+1).prod());
    for (int i = 1; i <= dims_.x(); ++i)
      for (int j = 1; j <= dims_.y(); ++j) {
        int count = 0;
        for (int k = 1; k <= dims_.z(); ++k) {
          count += grid.isKnownOccupied(Index(i-1,j-1,k-1));
          sums_[address(i,j,k)] = count + sum(i-1,j,k) + sum(i,j-1,k) - sum(i-1,j-1,k);
        }
      }
  }

  bool operator()(const Vec &lo, const Vec &hi) const {
    const Vec a = lo.array()-1.e-8, b = hi.array()+1.e-8;
    if ((a.array() < origin_.array()+.0001).any() ||
        (b.array() > upper_.array()-.0001).any()) return false;
    const Index l = ((a-origin_)/cell_).array().floor().cast<int>();
    const Index r = ((b-origin_)/cell_).array().floor().cast<int>().matrix()+Index::Ones();
    return sum(r.x(),r.y(),r.z()) - sum(r.x(),r.y(),l.z())
         - sum(r.x(),l.y(),r.z()) - sum(l.x(),r.y(),r.z())
         + sum(r.x(),l.y(),l.z()) + sum(l.x(),r.y(),l.z())
         + sum(l.x(),l.y(),r.z()) - sum(l.x(),l.y(),l.z()) == 0;
  }
};
}  // namespace recovery
}  // namespace ugp
