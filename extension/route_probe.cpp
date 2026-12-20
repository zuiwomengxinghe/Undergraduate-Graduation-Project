// SPDX-License-Identifier: GPL-3.0-only
// Offline search audit on complete point clouds. Grid coordinates are the
// same as GridMap. No calls to the optimizer or publications to the vehicle.
#include "route_grid.hpp"
#include "brake.hpp"
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_types.h>
#include <iomanip>
#include <iostream>
#include <sstream>

using namespace ugp;

struct Coordinates {
  Vec origin, size;
  void getRegion(Vec &o, Vec &s) { o=origin; s=size; }
  double getResolution() { return .1; }
  void posToIndex(const Vec &p, Eigen::Vector3i &v) {
    v=((p-origin)*10.).array().floor().cast<int>();
  }
  void indexToPos(const Eigen::Vector3i &i, Vec &v) {
    v=(i.cast<double>()+Vec::Constant(.5))*.1+origin;
  }
  std::vector<unsigned char> *mask;
  void setOccupied(const Vec &point) {
    if (!mask) return;
    Eigen::Vector3i u;
    posToIndex(point,u);
    const auto dims=(size*10.).array().round().cast<int>().eval();
    mask->at((u.x()*dims.y()+u.y())*dims.z()+u.z())=1;
  }
};

using Grid=RouteGrid<Coordinates>;

void output(const Grid::Points &path) {
  std::cout << path.size();
  for(const auto &p:path) std::cout << ' ' << p.transpose();
  std::cout<<'\n';
}

int main(int argc,char **argv) {
  const std::string mode=argc==2 ? argv[1] : "";
  const bool mask=mode=="--envelope-mask" || mode=="--layers-mask";
  const bool stop=mode=="--brake";
  const bool study=mode=="--study-envelope" || mode=="--study-layers";
  const bool layered=mode=="--layers" || mode=="--layers-mask" || stop || mode=="--study-layers";
  const bool envelope=mask || layered || study || mode=="--envelope";
  if (argc>1 && !envelope) return 2;
  std::ios::sync_with_stdio(false);
  std::cin.tie(nullptr);
  std::string header;
  if (!std::getline(std::cin,header)) return 2;
  Vec size, goal;
  size_t n;
  std::istringstream source(header);
  if (!(source>>n>>size.x()>>size.y()>>size.z()>>goal.x()>>goal.y()>>goal.z()) ||
      !n || n>10000000 || !size.allFinite() || size.minCoeff()<=0. || size.maxCoeff()>64.)
    return 2;
  const auto dims=(size*10.).array().round().cast<int>().eval();
  std::vector<unsigned char> output_mask;
  if (mask) output_mask.resize(dims.prod());
  Coordinates gm{Vec(-.5*size.x(),-.5*size.y(),-.01),size,mask?&output_mask:nullptr};
  Grid g(gm,.322,envelope,layered);
  pcl::PointCloud<pcl::PointXYZ>::Ptr xyz(new pcl::PointCloud<pcl::PointXYZ>);
  xyz->reserve(n);
  for(size_t i=0;i<n;++i) {
    float q[3];
    if (!std::cin.read(reinterpret_cast<char *>(q),sizeof(q))) return 2;
    xyz->push_back(pcl::PointXYZ(q[0],q[1],q[2]));
  }
  pcl::VoxelGrid<pcl::PointXYZ> filter;
  filter.setLeafSize(.1f,.1f,.1f);
  filter.setInputCloud(xyz);
  pcl::PointCloud<pcl::PointXYZ> cloud;
  filter.filter(cloud);
  for(const auto &p:cloud.points) g.insert(Vec(p.x,p.y,p.z));
  if (mask) {
    std::cout.write(reinterpret_cast<const char *>(output_mask.data()),output_mask.size());
    return 0;
  }
  std::cout<<std::setprecision(17);
  Vec x, v;
  while(std::cin>>x.x()>>x.y()>>x.z()>>v.x()>>v.y()>>v.z()) {
    if (study) {
      // Complete-map diagnosis only. The online node always keeps 45 000.
      int popped=0;
      const auto path=g.route(x,goal,2,&v,900000,&popped);
      std::cout<<popped<<' ';
      output(path);
      continue;
    }
    if (stop) {
      Vec acc;
      if (!(std::cin>>acc.x()>>acc.y()>>acc.z())) return 5;
      Controls cp;
      double h=0.;
      const auto test=[&g](const Vec &a,const Vec &b){return g.freeBox(a,b);};
      const bool ok=brake::fit({x,v,acc},test,9.,cp,h);
      std::cout<<h<<' '<<(ok ? cp.cols() : 0);
      if (ok) for (int j=0;j<cp.cols();++j) std::cout<<' '<<cp.col(j).transpose();
      std::cout<<'\n';
      continue;
    }
    auto a=g.route(x,goal,2,&v);
    auto b=g.route(x,goal,1,&v);
    Grid::Comparison report;
    auto c=g.compare(x,goal,v,report);
    const auto &expected=report.changed || a.empty() ? b : a;
    if (c.size()!=expected.size()) return 3;
    for(size_t k=0;k<c.size();++k) if ((c[k]-expected[k]).norm()>1.e-9) return 4;
    std::cout << int(report.tested) << ' ' << int(report.changed) << '\n';
    output(a); output(b);
  }
  return std::cin.eof() ? 0 : 2;
}
