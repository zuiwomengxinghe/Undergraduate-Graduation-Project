// SPDX-License-Identifier: GPL-3.0-only
#include "terminal.hpp"
#include <iostream>
#include <stdexcept>

using namespace ugp;

namespace {
int checks = 0;
void require(bool condition, const char *why) {
  if (!condition) throw std::runtime_error(why);
  ++checks;
}
}

int main() {
  TerminalCloud scene(Vec(-5.,-5.,0.), Vec(10.,10.,4.));
  auto allowed = [&](double x, double y, double z=1.) {
    const Vec p(x,y,z);
    return scene.free(p,p);
  };
  require(allowed(4.61,0.) && allowed(-4.61,0.), "inside map");
  require(!allowed(4.63,0.) && !allowed(-4.63,0.), "map limits");
  require(!allowed(0.,0.,.29) && !allowed(0.,0.,3.51), "height limits");
  require(!scene.free(Vec(0.,1.,1.),Vec(0.,0.,1.)), "inverted box");
  require(!allowed(NAN,1.), "nonfinite position");
  const Vec goal(1.5,0.,1.);
  const bend::Start from{Vec(-1.5,0.,1.),Vec(.9,0.,0.),Vec(.1,.1,0.)};
  Controls q;
  double h;
  require(scene.fit(from,goal,9.,q,h), "clear terminal approach");
  const Bounds b=bounds(q,h);
  require(b.speed<=2.000002 && b.acceleration<=3.000002 && b.peak_jerk<=9.000002,
          "derivative bounds");
  require(((q.col(0)+4*q.col(1)+q.col(2))/6.-from.p).norm()<1e-10, "initial p");
  require(((q.col(2)-q.col(0))/(2*h)-from.v).norm()<1e-10, "initial v");
  require(((q.col(0)-2*q.col(1)+q.col(2))/(h*h)-from.a).norm()<1e-10, "initial a");
  require((q.rightCols(3).colwise()-goal).norm()<1e-10, "stationary goal");
  const bend::Start still{Vec(0.,0.,1.), Vec::Zero(), Vec::Zero()};
  require(!scene.fit(still,Vec(.49,0.,1.),9.,q,h), "too close");
  require(scene.fit(still,Vec(.5,0.,1.),9.,q,h), "half metre");
  require(!scene.fit(still,Vec(3.81,0.,1.),9.,q,h), "too far");
  scene.insert(Vec(0.,0.,1.));
  scene.insert(Vec(.0007,.0008,1.0004));
  scene.insert(Vec(NAN,0.,1.));
  scene.insert(Vec(300.,0.,1.));
  require(!allowed(.4305,0.) && allowed(.4315,0.), "deduplication guard");
  require(allowed(-.34,.34) && !allowed(.30,.30), "Euclidean corner");
  require(!scene.free(Vec(-.65,0.,1.),Vec(.66,0.,1.)), "interior obstacle");
  require(!scene.fit(from,goal,9.,q,h), "blocked shortcut");
  require(!scene.fit(still,goal,9.,q,h), "blocked start");
  scene.insert(goal);
  require(!scene.fit(from,goal,9.,q,h), "blocked destination");
  std::cout << checks << " terminal checks passed.\n";
}
