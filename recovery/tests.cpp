// SPDX-License-Identifier: GPL-3.0-only
#include "scene.hpp"
#include "protection.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace ugp;
using namespace ugp::recovery;

void check(bool test, const char *what) {
  if (!test) throw std::runtime_error(what);
}

Plan attempt(const Scene &s, const std::string &expected = "recovered") {
  const BoxFree free = [&](const Vec &lo, const Vec &hi) { return s.free(lo, hi); };
  const auto out = solve(s.p, free);
  check(out.status == expected, out.status.c_str());
  if (expected != "recovered") {
    check(out.q.cols() == 0 && out.h == 0., "failed request returned a curve");
    return out;
  }
  const auto &q = out.q;
  const int k = q.cols()-3;
  const auto b = bounds(q, out.h);
  check(b.speed <= 2. && b.acceleration <= 3. && b.peak_jerk <= 15., "dynamic bound");
  check(certify(q, free, .23), "uncertified output");
  check(((q.col(0)+4.*q.col(1)+q.col(2))/6.-s.p.start).norm() < 1.e-10, "start");
  check(((q.col(2)-q.col(0))/(2.*out.h)-s.p.velocity).norm() < 1.e-10, "start velocity");
  check((q.col(2)-2.*q.col(1)+q.col(0)).norm() < 1.e-10, "start acceleration");
  check((q.rightCols(3).colwise()-s.p.goal).norm() < 1.e-10 && k > 0, "goal and rest");
  return out;
}

int main() {
  Scene open;
  open.p.lower = Vec(-3., -2., 0.);
  open.p.upper = Vec(3., 2., 3.);
  open.p.start = Vec(-2., 0., 1.2);
  open.p.goal = Vec(2., 0., 1.2);
  open.p.velocity = Vec(.8, -.1, 0.);
  check(attempt(open).expanded == 0, "line of sight");
  Scene blocked = open;
  blocked.addBox({-.2,-2.,0.}, {.2,2.,3.});
  attempt(blocked, "no_guide");
  blocked.p.start.x() = -.4;
  attempt(blocked, "endpoint_blocked");
  blocked.p.start = open.p.start;
  blocked.p.goal = Vec(.55,0.,1.);
  attempt(blocked, "endpoint_blocked");
  Scene jump = open;
  jump.addBox({-.3,-2.,0.}, {.3,2.,1.5});
  check(attempt(jump).q.row(2).maxCoeff() > 1.83, "overflight");
  Scene narrow = open;
  narrow.p.velocity.setZero();
  narrow.addBox({-.2,-2.,0.}, {.2,-.4,3.});
  narrow.addBox({-.2,.7,0.}, {.2,2.,3.});
  check(attempt(narrow).searches > 1, "finer resolution required");
  Scene invalid = open;
  invalid.p.velocity = Vec(2.1,0.,0.);
  attempt(invalid, "initial_speed");
  invalid.p.velocity.x() = std::numeric_limits<double>::quiet_NaN();
  try {
    attempt(invalid);
    throw std::runtime_error("accepted non-finite state");
  } catch (const std::invalid_argument &) {}
  Scene cells;
  cells.addBox({0.,0.,0.}, {1.,1.,1.});
  for (const Vec &x : {Vec(1.2, .4, .4), Vec(.4, -.2, .4), Vec(.4, .4, 1.1)})
    check(!cells.free(x,x), "touching inflated voxel");
  for (const Vec &x : {Vec(1.201, .4, .4), Vec(.4, -.201, .4), Vec(.4, .4, 1.101)})
    check(cells.free(x,x), "outside inflated voxel");
  const std::vector<Solid> solids{{Vec::Zero(), Vec::Ones()}};
  const BoxFree free = [&](const Vec &lo, const Vec &hi) { return cells.free(lo,hi); };
  Controls q(3, 4);
  q.colwise() = Vec(1.33, .5, .5);
  check(!bodyClear(q, solids), "tangent sphere");
  q.colwise() = Vec(1.24, 1.24, .5);
  check(bodyClear(q, solids), "corner with Euclidean clearance");
  check(!bodyClearInflated(q, free, Vec(.2,.2,.1)), "conservative box margin");
  q.colwise() = Vec(.5, .5, 1.34);
  check(bodyClear(q, solids) && bodyClearInflated(q, free, Vec(.2,.2,.1)), "safe overflight");
  for (int i = 0; i < 4; ++i) q.col(i) = Vec(-4.+3.*i, .5, .5);
  check(!bodyClear(q, solids), "mid-span collision");
  std::cout << "Recovery tests passed\n";
}
