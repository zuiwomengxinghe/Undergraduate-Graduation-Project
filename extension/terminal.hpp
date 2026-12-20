// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "bend.hpp"
#include <algorithm>
#include <cstdint>
#include <stdexcept>
#include <unordered_set>
#include <vector>

namespace ugp {

// Keep the Cartesian locations of the *observed* cloud samples. The coarse
// buckets provide a broad phase only: certification uses Euclidean distances
// to the actual 10 cm cubes, not a count of inflated raster cells.
class TerminalCloud {
  using I = Eigen::Vector3i;
  Vec origin_, end_;
  I dims_;
  std::vector<std::vector<Vec>> cells_;
  std::unordered_set<uint64_t> samples_;

  I index(const Vec &v) const {
    return ((v-origin_+Vec::Ones())*2.).array().floor().cast<int>();
  }
  int offset(int x,int y,int z) const {
    return (x*dims_.y()+y)*dims_.z()+z;
  }
 public:
  TerminalCloud(const Vec &origin, const Vec &size)
      : origin_(origin), end_(origin+size) {
    if (!origin.allFinite() || !size.allFinite() ||
        (size.array()<=0.).any() || (size.array()>64.).any())
      throw std::invalid_argument("Invalid terminal map bounds");
    dims_=((size+Vec::Constant(2.))*2.).array().ceil().cast<int>();
    cells_.resize(dims_.prod());
    samples_.reserve(65536);
  }

  void insert(const Vec &point) {
    if (!point.allFinite()) return;
    const I i=index(point);
    if ((i.array()<0).any() || (i.array()>=dims_.array()).any()) return;
    // Repeated observations share a 1 mm key. A 1 mm enlargement of
    // each cube below covers any discarded point in the same bin.
    const I mm=((point-origin_+Vec::Ones())*1000.).array().floor().cast<int>();
    const uint64_t id=(uint64_t(mm.x())<<34)|(uint64_t(mm.y())<<17)|uint64_t(mm.z());
    if (samples_.insert(id).second)
      cells_[offset(i.x(),i.y(),i.z())].push_back(point);
  }

  // Radius 322 mm for the vehicle plus 58 mm of reserve. Apply the
  // distance test to a Bézier hull box, never just to its midpoint.
  bool free(const Vec &lo,const Vec &hi) const {
    constexpr double R=.380, H=.051;
    if (!lo.allFinite() || !hi.allFinite() || (lo.array()>hi.array()).any()) return false;
    if ((lo.head<2>()-origin_.head<2>()).minCoeff()<R ||
        (end_.head<2>()-hi.head<2>()).minCoeff()<R ||
        lo.z()<origin_.z()+.30 || hi.z()>end_.z()-.50) return false;
    const I a=index(lo-Vec::Constant(H+R+1e-9));
    const I b=index(hi+Vec::Constant(H+R+1e-9));
    const Vec p=lo-Vec::Constant(H), q=hi+Vec::Constant(H);
    for(int i=a.x();i<=b.x();++i)
      for(int j=a.y();j<=b.y();++j)
        for(int k=a.z();k<=b.z();++k) {
          const auto &bin=cells_[offset(i,j,k)];
          for(const auto &v:bin) {
            const Vec sep=(p-v).cwiseMax(v-q).cwiseMax(0.);
            if (sep.squaredNorm()<=R*R) return false;
          }
        }
    return true;
  }

  bool fit(const bend::Start &start, const Vec &goal, double jerk, Controls &q, double &h) const {
    const double d=(goal-start.p).norm();
    if (!(d>=.5 && d<=3.8) || !free(start.p,start.p) || !free(goal,goal)) return false;
    const BoxFree test=[this](const Vec &p,const Vec &v){return free(p,v);};
    return bend::fit(start,{start.p,goal},{0.,d},1,test,jerk,q,h,.5);
  }
};

}  // namespace ugp
