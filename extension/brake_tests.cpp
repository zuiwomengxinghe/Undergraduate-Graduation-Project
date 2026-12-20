// SPDX-License-Identifier: GPL-3.0-only
#include "brake.hpp"
#include <iostream>
#include <random>
#include <stdexcept>

using namespace ugp;

int checks=0;
void require(bool ok,const char *why) {
  if (!ok) throw std::runtime_error(why);
  ++checks;
}

int main() {
  const BoxFree open=[](const Vec &,const Vec &){return true;};
  double h=0.;
  Controls q;
  std::mt19937 gen(1977);
  std::uniform_real_distribution<double> sample(-1.,1.);
  for (int i=0;i<500;++i) {
    Vec p,v,a;
    for (int k=0;k<3;++k) {
      p[k]=sample(gen)*18.;
      v[k]=sample(gen);
      a[k]=sample(gen);
    }
    v.normalize(); a.normalize();
    v*=(i%17)*.09; a*=(i%13)*.19;
    require(brake::fit({p,v,a},open,9.,q,h),"feasible state");
    const auto b=bounds(q,h);
    require(b.speed<=2.000002 && b.acceleration<=3.000003 && b.peak_jerk<=9.000001,
            "derivative check");
    require(((q.col(0)+4.*q.col(1)+q.col(2))/6.-p).norm()<1.e-10,"initial position");
    require(((q.col(2)-q.col(0))/(2.*h)-v).norm()<1.e-10,"initial velocity");
    require(((q.col(2)-2.*q.col(1)+q.col(0))/(h*h)-a).norm()<1.e-9,"initial acceleration");
    require((q.rightCols(3).colwise()-q.col(q.cols()-1)).norm()<1.e-10,"stationary endpoint");
  }
  const bend::Start s={Vec::Zero(),Vec(1.5,0.,0.),Vec::Zero()};
  const BoxFree thin=[](const Vec &a,const Vec &b) { return a.x()>.01001 || b.x()<.01; };
  require(!brake::fit(s,thin,9.,q,h),"thin wall cannot be skipped");
  require(!brake::fit(s,open,0.,q,h),"invalid rate");
  require(!brake::fit({s.p,Vec(2.01,0.,0.),s.a},open,9.,q,h),"initial speed");
  require(!brake::fit({s.p,s.v,Vec(0.,3.1,0.)},open,9.,q,h),"initial acceleration");
  std::cout<<checks<<" braking checks passed.\n";
}
