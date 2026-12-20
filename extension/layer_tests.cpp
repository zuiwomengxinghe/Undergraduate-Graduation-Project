// SPDX-License-Identifier: GPL-3.0-only
#include "route_grid.hpp"
#include <cmath>
#include <iostream>
#include <random>
#include <stdexcept>

using namespace ugp;
using Index=Eigen::Vector3i;

struct GridMock {
  Vec origin=Vec(-2.,-2.,-.01);
  bool occupied[40][40][30]{};
  void getRegion(Vec &o,Vec &s) { o=origin; s=Vec(4.,4.,3.); }
  double getResolution() { return .1; }
  void posToIndex(const Vec &p,Index &u) { u=((p-origin)*10.).array().floor().cast<int>(); }
  void indexToPos(const Index &u,Vec &p) { p=origin+.1*(u.cast<double>()+Vec::Constant(.5)); }
  void setOccupied(const Vec &p) {
    Index u;
    posToIndex(p,u);
    occupied[u.x()][u.y()][u.z()]=true;
  }
};

int checks=0;
void require(bool ok,const char *why) {
  if (!ok) throw std::runtime_error(why);
  ++checks;
}

int main() {
  using Grid=RouteGrid<GridMock>;
  GridMock map;
  Grid layered(map,.322,true,true);
  std::vector<Vec> obs;
  std::mt19937 gen(1927);
  std::uniform_real_distribution<double> xy(-1.7,1.7),z(-.1,3.1),len(.001,.32);
  for (int i=0;i<43;++i) {
    const double x=xy(gen),y=xy(gen),h=z(gen);
    obs.emplace_back(x,y,h);
    layered.insert(obs.back());
  }
  require(layered.seen==43,"individual point count");
  // Slow independent reference: enlarge the query to all horizontal and
  // vertical cells that intersect it, then test point-to-prism distances.
  auto direct=[&](const Vec &lo,const Vec &hi) {
    const Vec scale(.1,.1,.005);
    Vec a,b;
    for(int k=0;k<3;++k) {
      a[k]=map.origin[k]+std::floor((lo[k]-map.origin[k]-1.e-9)/scale[k])*scale[k];
      b[k]=map.origin[k]+(std::floor((hi[k]-map.origin[k]+1.e-9)/scale[k])+1)*scale[k];
    }
    if (a.x() < -2.-1.e-9 || a.y() < -2.-1.e-9 || b.x()>2.+1.e-9 || b.y()>2.+1.e-9 ||
        a.z()<.19-1.e-9 || b.z()>2.49+1.e-9) return false;
    for (const auto &p:obs) {
      const auto d=(p-a.cwiseMax(b.cwiseMin(p))).cwiseAbs().eval();
      if (d.z()<=.231 && std::hypot(std::max(0.,d.x()-.051),std::max(0.,d.y()-.051))<=.442)
        return false;
    }
    return true;
  };
  for(int i=0;i<40;++i) for(int j=0;j<40;++j) for(int k=0;k<30;++k) {
    Vec p;
    map.indexToPos(Index(i,j,k),p);
    const bool expected=direct(p,p);
    require(expected!=map.occupied[i][j][k],"coarse search nodes");
    require(layered.freeBox(p,p)==expected,"closed sublayers at a search node");
  }
  for(int i=0;i<20000;++i) {
    const double x=xy(gen),y=xy(gen),h=z(gen),dx=len(gen),dy=len(gen),dz=3*len(gen);
    const Vec a(x,y,h),b=a+Vec(dx,dy,dz);
    require(layered.freeBox(a,b)==direct(a,b),"arbitrary box including multiple words");
  }
  GridMock wall;
  Grid pinch(wall,.322,true,true);
  pinch.insert(Vec(0.,0.,.8));
  const Vec good(.05,.05,1.04),low(.05,.05,1.03);
  require(pinch.freeBox(good,good),"clear height in a partially obstructed voxel");
  require(!pinch.freeBox(low,good),"box must cover the full altitude range");
  pinch.insert(Vec(-.3,-.2,.8));
  const Vec contact(-.38386537,.22259425,.83785086);
  require(!pinch.freeBox(contact,contact),"lateral contact remains blocked");
  std::cout<<checks<<" layered enclosure checks passed.\n";
}
