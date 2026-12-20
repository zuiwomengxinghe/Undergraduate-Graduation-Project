// SPDX-License-Identifier: GPL-3.0-only
#include "route_grid.hpp"
#include <cmath>
#include <iostream>
#include <random>
#include <stdexcept>

using namespace ugp;
using Index=Eigen::Vector3i;

struct Map {
  Vec origin=Vec(-2.,-2.,-.01);
  void getRegion(Vec &o,Vec &s) { o=origin; s=Vec(4.,4.,3.); }
  double getResolution() { return .1; }
  void posToIndex(const Vec &p,Index &u) { u=((p-origin)*10).array().floor().cast<int>(); }
  void indexToPos(const Index &u,Vec &p) { p=origin+.1*(u.cast<double>()+Vec::Constant(.5)); }
  void setOccupied(const Vec &) {}
};

int checks=0;
void require(bool ok,const char *message) {
  if (!ok) throw std::runtime_error(message);
  ++checks;
}

int main() {
  Map map;
  RouteGrid<Map> legacy(map,.322), modern(map,.322,true);
  // A translated, rotated copy of the lateral-clearance incident.
  const Vec cloud(-.30000019,-.200000003,.80000001);
  const Vec ref(-.38386537,.22259425,.83785086);
  legacy.insert(cloud);
  modern.insert(cloud);
  require(legacy.freeBox(ref,ref),"legacy raster must reproduce the incident");
  require(!modern.freeBox(ref,ref),"insufficient lateral margin");
  modern.insert(cloud);
  modern.insert(Vec(NAN,0.,1.));
  require(modern.seen==1,"repeated and nonfinite input");
  // Two distinct samples in a single raw grid cell must both contribute.
  const Vec a(.001,.001,1.), b(.099,.099,1.), query(.555,.055,1.);
  RouteGrid<Map> two(map,.322,true);
  two.insert(a);
  require(two.freeBox(query,query),"first return alone");
  two.insert(b);
  require(!two.freeBox(query,query) && two.seen==2,"later return in same cell");
  // Compare the bitset to direct, independent box-separation calculations.
  RouteGrid<Map> raster(map,.322,true);
  std::mt19937 generator(127);
  std::uniform_real_distribution<double> xy(-1.5,1.5),z(.25,2.50);
  std::vector<Vec> obs;
  for(int i=0;i<37;++i) {
    const double x=xy(generator),y=xy(generator),h=z(generator);
    obs.emplace_back(x,y,h);
    raster.insert(obs.back());
  }
  require(raster.seen==int(obs.size()),"unique observations");
  for(int i=0;i<40;++i) for(int j=0;j<40;++j) for(int k=0;k<30;++k) {
    const Vec lo=map.origin+.1*Index(i,j,k).cast<double>();
    const Vec hi=lo+Vec::Constant(.1);
    const Vec pos=.5*(lo+hi);
    bool clear=pos.z()>=.21 && pos.z()<2.50;
    for(const auto &p:obs) {
      const Vec d=(p-lo.cwiseMax(hi.cwiseMin(p))).cwiseAbs();
      const double h=std::hypot(std::max(0.,d.x()-.051),std::max(0.,d.y()-.051));
      if (h<=.442 && d.z()<=.231) { clear=false; break; }
    }
    require(raster.freeBox(pos,pos)==clear,"cell classification");
  }
  std::cout<<checks<<" tracking envelope checks passed.\n";
}
