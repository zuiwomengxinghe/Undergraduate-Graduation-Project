// SPDX-License-Identifier: GPL-3.0-only
// Counterfactual local plans: one upstream result is shared by all postprocessors.
#include "grid.hpp"
#include <plan_manage/planner_manager.h>
#include <array>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace {
using namespace ugp;
using Clock = std::chrono::steady_clock;
using ego_planner::UniformBspline;

struct Record {
  std::string id;
  Vec start, goal, v;
  std::vector<std::array<double, 6>> boxes;
};

bool readRecord(std::istream &input, Record &r) {
  if (!(input >> r.id)) return false;
  size_t n;
  for (auto p : {&r.start, &r.goal, &r.v})
    for (int k = 0; k < 3; ++k) input >> (*p)[k];
  if (!(input >> n) || n > 10000) throw std::runtime_error("Bad scene " + r.id);
  r.boxes.resize(n);
  for (auto &box : r.boxes)
    for (double &x : box) if (!(input >> x)) throw std::runtime_error("Bad box");
  return true;
}

void fillMap(GridMap &grid, const Record &r, double inflation) {
  grid.resetBuffer();
  const double cell = grid.getResolution();
  const int n = static_cast<int>(std::ceil(inflation / cell));
  // Same as GridMap::cloudCallback, without the limited field of view: x,y
  // inflation uses ceil(r / resolution); z is explicitly one voxel upstream.
  const int pad[] = {n, n, 1};
  for (const auto &box : r.boxes) {
    int a[3], b[3];
    for (int k = 0; k < 3; ++k) {
      a[k] = std::lround(box[k] / cell) - pad[k];
      b[k] = std::lround(box[k+3] / cell) + pad[k];
    }
    for (int i = a[0]; i < b[0]; ++i)
      for (int j = a[1]; j < b[1]; ++j)
        for (int k = a[2]; k < b[2]; ++k)
          grid.setOccupied(cell * Vec(i + 0.5, j + 0.5, k + 0.5));
  }
}

double elapsed(Clock::time_point begin) {
  return std::chrono::duration<double, std::micro>(Clock::now() - begin).count();
}

void dump(std::ostream &out, const Record &r, int rep, const std::string &mode,
          double base_us, double add_us, double h, const Result &res,
          const BoxFree &free, double w) {
  const auto &q = res.q;
  auto b = bounds(q, h);
  UniformBspline s(q, 3, h);
  const double j = s.getJerk();
  if (!std::isfinite(j) || std::abs(j - b.jerk_integral) > 1e-7 * (1 + j))
    throw std::runtime_error("Inconsistent jerk integral in " + r.id);
  out << r.id << ',' << rep << ',' << mode << ',' << res.status << ','
      << base_us << ',' << add_us << ',' << h << ',' << w << ','
      << res.alpha << ',' << res.shift << ',' << res.trials << ','
      << clearanceBand(q, free) << ',' << b.jerk_integral << ',' << b.peak_jerk
      << ',' << b.speed << ',' << b.acceleration << ',' << b.speed_axis << ','
      << b.acceleration_axis << ',';
  // Column-major flattening. Preserve full precision once for independent checks.
  if (rep == 0) {
    for (int c = 0; c < q.size(); ++c) out << (c == 0 ? "" : " ") << q.data()[c];
  }
  out << '\n';
}

void process(const Record &r, ego_planner::EGOPlannerManager &planner,
             double inflation, int repeats, bool pilot, std::ofstream &out) {
  GridMap &grid = *planner.grid_map_;
  fillMap(grid, r, inflation);
  const BoxFree free = fromGrid(grid);
  Params p;
  p.speed = planner.pp_.max_vel_;
  p.acceleration = planner.pp_.max_acc_;
  for (int rep = 0; rep < repeats; ++rep) {
    auto start = Clock::now();
    bool ok = planner.reboundReplan(r.start, r.v, Vec::Zero(), r.goal, Vec::Zero(), true, false);
    const double base_us = elapsed(start);
    if (!ok) {
      out << r.id << ',' << rep << ",base,planner_failed," << base_us << ",0,,,,,,,,,,,,,\n";
      continue;
    }
    auto &s = planner.local_data_.position_traj_;
    const double h = s.getInterval();
    const Controls q = s.getControlPoint();
    start = Clock::now();
    const Result guarded = refine(q, h, free, p);
    const double add_us = elapsed(start);
    Result base;
    base.q = q;
    base.status = "planned";
    dump(out, r, rep, "base", base_us, 0., h, base, free, 0.);
    dump(out, r, rep, "guard", base_us, add_us, h, guarded, free, p.weight);
    if (rep != 0) continue;
    // Counterfactuals only: never sent to the controller.
    Result raw;
    raw.status = "offline_only";
    raw.q = q + direction(q, p.weight);
    raw.alpha = 1.0;
    raw.shift = (raw.q - q).colwise().norm().maxCoeff();
    dump(out, r, rep, "raw", base_us, -1., h, raw, free, p.weight);
    Params zero = p;
    zero.keep_band = false;
    zero.protected_pad = 0.;
    const auto no_band = refine(q, h, free, zero);
    dump(out, r, rep, "zero", base_us, -1., h, no_band, free, p.weight);
    Params band = p;
    band.protected_pad = 0.;
    const auto band_only = refine(q, h, free, band);
    dump(out, r, rep, "band", base_us, -1., h, band_only, free, p.weight);
    Params plain = p;
    plain.constrained = false;
    const auto post_check = refine(q, h, free, plain);
    dump(out, r, rep, "post", base_us, -1., h, post_check, free, p.weight);
    if (pilot) {
      for (double w : {0.001, 0.003, 0.01, 0.03, 0.1, 0.3, 1.0}) {
        Params sub = p;
        sub.weight = w;
        auto test = refine(q, h, free, sub);
        dump(out, r, rep, "sweep_" + std::to_string(w), base_us, -1., h, test, free, w);
      }
    }
  }
  out.flush();
}
}  // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "ego_benchmark");
  if (argc != 5) {
    std::cerr << "Usage: ego_benchmark input.txt measurements.csv repeats pilot|test\n";
    return 2;
  }
  ros::NodeHandle nh("~");
  std::ifstream input(argv[1]);
  std::ofstream out(argv[2]);
  const int repeats = std::stoi(argv[3]);
  if (!input || !out || repeats < 1 || !nh.hasParam("grid_map/resolution")) return 2;
  out << std::setprecision(17)
      << "id,rep,mode,status,plan_us,extra_us,h,weight,alpha,shift,trials,band,"
         "jerk,peak_jerk,v_bound,a_bound,v_axis,a_axis,controls\n";
  ego_planner::EGOPlannerManager planner;
  ego_planner::PlanningVisualization::Ptr vis(new ego_planner::PlanningVisualization(nh));
  planner.initPlanModules(nh, vis);
  const double inflation = nh.param("grid_map/obstacles_inflation", 0.199);
  Record r;
  int n = 0;
  while (ros::ok() && readRecord(input, r)) {
    process(r, planner, inflation, repeats, std::string(argv[4]) == "pilot", out);
    ++n;
  }
  std::cerr << "Processed " << n << " scenes, " << repeats << " call(s) per scene.\n";
  return n && input.eof() && out.good() ? 0 : 1;
}
