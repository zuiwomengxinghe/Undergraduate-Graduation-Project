// SPDX-License-Identifier: GPL-3.0-only
#include "scene.hpp"
#include <chrono>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace {
using namespace ugp;
using namespace ugp::recovery;
using Clock = std::chrono::steady_clock;

Vec readVec() {
  Vec v;
  if (!(std::cin >> v.x() >> v.y() >> v.z())) throw std::runtime_error("Truncated vector");
  return v;
}

void sample(const std::string &id, const Scene &s, int repeats) {
  BoxFree free = [&s](const Vec &lo, const Vec &hi) { return s.free(lo, hi); };
  Plan first;
  for (int rep = 0; rep < repeats; ++rep) {
    const auto begin = Clock::now();
    Plan out = solve(s.p, free);
    const double us = std::chrono::duration<double, std::micro>(Clock::now()-begin).count();
    if (rep == 0) first = out;
    if (first.status != out.status || first.h != out.h ||
        first.q.cols() != out.q.cols() || first.q != out.q)
      throw std::runtime_error("Inconsistent repetitions for " + id);
    std::cout << id << ',' << rep << ',' << out.status << ',' << us << ',' << out.expanded << ','
              << out.searches << ',' << out.fits << ',' << out.pitch << ',' << out.route_pad
              << ',' << out.weight << ',' << out.h << ',';
    if (!rep) {
      for (size_t k = 0; k < out.waypoints.size(); ++k)
        std::cout << (k ? " " : "") << out.waypoints[k].transpose();
    }
    std::cout << ',';
    if (!rep) {
      for (int i = 0; i < out.q.size(); ++i)
        std::cout << (i ? " " : "") << out.q.data()[i];
    }
    std::cout << '\n';
  }
}
}  // namespace

int main(int argc, char **argv) {
  if (argc != 2) return 2;
  const int repeats = std::stoi(argv[1]);
  if (repeats < 1) return 2;
  std::cout << std::setprecision(17)
            << "id,rep,status,solve_us,expanded,searches,fits,pitch,route_pad,weight,h,guide,controls\n";
  std::string id;
  while (std::cin >> id) {
    Scene s;
    s.p.start = readVec();
    s.p.goal = readVec();
    s.p.velocity = readVec();
    int count = 0;
    if (!(std::cin >> count) || count < 0 || count > 10000) return 2;
    for (int i = 0; i < count; ++i) {
      const Vec lo = readVec(), hi = readVec();
      s.addBox(lo, hi);
    }
    sample(id, s, repeats);
  }
  return std::cin.eof() && std::cout.good() ? 0 : 2;
}
