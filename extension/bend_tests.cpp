// SPDX-License-Identifier: GPL-3.0-only
#include "bend.hpp"
#include <iostream>
#include <stdexcept>

using namespace ugp;

namespace {
int checks = 0;
void require(bool ok, const char *what) {
  if (!ok) throw std::runtime_error(what);
  ++checks;
}
}

int main() {
  const BoxFree anywhere = [](const Vec &,const Vec &){ return true; };
  const BoxFree wall = [](const Vec &lo,const Vec &hi) {
    return (lo.x()>1.872 || hi.x()<1.871);
  };
  for (double v : {0.,.55,1.25,1.7}) {
    for (double a : {-.20,.0,.25}) {
      for (double y : {-.85,0.,.85}) {
        const bend::Start s{Vec(0.,0.,1.),Vec(v,0.,0.),Vec(a,0.,0.)};
        std::vector<Vec> path{s.p,Vec(1.35,0.,1.),Vec(2.5,y,1.15),Vec(3.8,y,1.15)};
        std::vector<double> len{0.};
        for (int i=1;i<4;++i) len.push_back(len.back()+(path[i]-path[i-1]).norm());
        Controls q;
        double h;
        bool ok=bend::fit(s,path,len,3,anywhere,9.,q,h);
        require(ok,"gentle bend should fit");
        const Bounds b=bounds(q,h);
        require(b.speed<=2.000002 && b.acceleration<=3.000002 && b.peak_jerk<=9.000002,
                "complete spline bounds");
        require(((q.col(0)+4*q.col(1)+q.col(2))/6.-s.p).norm()<1e-10, "initial p");
        require(((q.col(2)-q.col(0))/(2*h)-s.v).norm()<1e-10, "initial v");
        require(((q.col(0)-2*q.col(1)+q.col(2))/(h*h)-s.a).norm()<1e-10, "initial a");
        require((q.rightCols(3).colwise()-path.back()).norm()<1e-10,"stationary goal");
        require(!bend::fit(s,path,len,3,wall,9.,q,h),"thin full-height wall");
      }
    }
  }
  std::cout << checks << " turn fitting checks passed.\n";
}
