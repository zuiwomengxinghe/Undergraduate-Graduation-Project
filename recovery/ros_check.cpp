// SPDX-License-Identifier: GPL-3.0-only
// Replay the archived cases with actual upstream GridMap and UniformBspline.
#include "grid_snapshot.hpp"
#include "planner.hpp"
#include "protection.hpp"
#include <bspline_opt/uniform_bspline.h>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace {
using namespace ugp;
using namespace ugp::recovery;
using Clock = std::chrono::steady_clock;

void require(bool ok, const std::string &what) {
  if (!ok) throw std::runtime_error(what);
}

double elapsed(Clock::time_point then) {
  return std::chrono::duration<double, std::micro>(Clock::now()-then).count();
}

Vec readVec() {
  Vec v;
  if (!(std::cin >> v.x() >> v.y() >> v.z())) throw std::runtime_error("Invalid vector");
  return v;
}

Controls readControls() {
  int n = 0;
  require(bool(std::cin >> n) && n >= 0 && n <= 4096, "Invalid control count");
  Controls q(3, n);
  for (int i = 0; i < n; ++i) q.col(i) = readVec();
  return q;
}

void load(GridMap &grid) {
  grid.resetBuffer();
  int count;
  require(bool(std::cin >> count) && count >= 0 && count < 10000, "Invalid scene");
  const double cell = grid.getResolution();
  const Eigen::Vector3i pad(2,2,1);
  for (int n = 0; n < count; ++n) {
    const Eigen::Vector3i lo = (readVec()/cell).array().round().cast<int>().matrix()-pad;
    const Eigen::Vector3i hi = (readVec()/cell).array().round().cast<int>().matrix()+pad;
    for (int i = lo.x(); i < hi.x(); ++i)
      for (int j = lo.y(); j < hi.y(); ++j)
        for (int k = lo.z(); k < hi.z(); ++k)
          grid.setOccupied(cell*Vec(i+.5, j+.5, k+.5));
  }
}

void process(GridMap &grid, const std::string &id, std::ofstream &out) {
  Problem p;
  std::string mode;
  std::cin >> mode;
  p.start = readVec();
  p.goal = readVec();
  p.velocity = readVec();
  load(grid);
  const Controls old = readControls();
  double h = 0.;
  require(bool(std::cin >> h) && h > 0., id);
  const Controls q = readControls();
  const BoxFree free = fromGrid(grid);
  const bool original = old.cols() && certify(old, free);
  require(original == (mode == "keep" || mode == "near_body"), id+" original eligibility");
  const bool conservative = original && bodyClearInflated(old, free, Vec(.2,.2,.1));
  const bool replace = mode != "keep";
  double snapshot_us = 0., solve_us = 0.;
  if (replace) {
    const auto start = Clock::now();
    const GridSnapshot snapshot(grid);
    snapshot_us = elapsed(start);
    const auto plan_start = Clock::now();
    const Plan repeated = solve(p, std::cref(snapshot));
    solve_us = elapsed(plan_start);
    require(repeated.status == "recovered" && repeated.h == h &&
            repeated.q.cols() == q.cols() && repeated.q == q, id+" GridMap replay");
  }
  require(certify(q, free, replace ? .23 : 0.), id+" direct GridMap check");
  ego_planner::UniformBspline spline(q, 3, h);
  const double t = spline.getTimeSum();
  require(std::abs(t-(q.cols()-3)*h) < 1.e-9, id+" duration");
  const double err = std::max((spline.evaluateDeBoorT(0.)-p.start).norm(),
                              (spline.evaluateDeBoorT(t)-p.goal).norm());
  require(err < (replace ? 1.e-8 : .2), id+" endpoints");
  const double integral = spline.getJerk();
  require(std::abs(integral-bounds(q,h).jerk_integral) < 1.e-7*(1.+integral), id+" integral");
  if (replace) {
    auto v = spline.getDerivative(), a = v.getDerivative();
    require((v.evaluateDeBoorT(0.)-p.velocity).norm() < 1.e-8 &&
            v.evaluateDeBoorT(t).norm() < 1.e-8 && a.evaluateDeBoorT(0.).norm() < 1.e-8 &&
            a.evaluateDeBoorT(t).norm() < 1.e-8, id+" boundary derivatives");
    double ratio;
    spline.setPhysicalLimits(p.max_speed, p.max_acc, 0.);
    require(spline.checkFeasibility(ratio), id+" dynamics");
  }
  out << id << ',' << mode << ',' << original << ',' << conservative << ','
      << err << ',' << integral << ',' << snapshot_us << ',' << solve_us << '\n';
}
}  // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "recovery_check");
  if (argc != 2) return 2;
  ros::NodeHandle nh("~");
  if (!nh.hasParam("grid_map/resolution")) return 2;
  GridMap grid;
  grid.initMap(nh);
  require(std::abs(grid.getResolution()-.1) < 1.e-10 &&
          std::ceil(nh.param("grid_map/obstacles_inflation", 0.)/grid.getResolution()) == 2,
          "Use config/planner.yaml");
  std::ofstream out(argv[1]);
  out << std::setprecision(17)
      << "id,mode,original_ok,grid_clear,max_endpoint_error_m,jerk_integral,snapshot_us,solve_us\n";
  std::string id;
  while (std::cin >> id) process(grid, id, out);
  return std::cin.eof() && out.good() ? 0 : 2;
}
