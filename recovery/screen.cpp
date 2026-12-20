// SPDX-License-Identifier: GPL-3.0-only
#include "protection.hpp"
#include "scene.hpp"
#include <chrono>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace ugp;
using namespace ugp::recovery;

int main(int argc, char **argv) {
  if (argc != 2) return 2;
  const int repeats = std::stoi(argv[1]);
  if (repeats < 1) return 2;
  std::cout << std::setprecision(17) << "id,rep,solid_clear,check_us,grid_clear\n";
  std::string id;
  while (std::cin >> id) {
    int n, count;
    if (!(std::cin >> n >> count) || n < 4 || n > 4096 || count < 0 || count > 10000) return 2;
    Controls q(3,n);
    for (int i = 0; i < q.size(); ++i)
      if (!(std::cin >> q.data()[i])) return 2;
    Scene scene;
    std::vector<Solid> solids(count);
    for (auto &b : solids) {
      if (!(std::cin >> b.lo.x() >> b.lo.y() >> b.lo.z() >> b.hi.x() >> b.hi.y() >> b.hi.z()))
        return 2;
      scene.addBox(b.lo, b.hi);
    }
    const BoxFree free = [&](const Vec &lo, const Vec &hi) { return scene.free(lo, hi); };
    const bool projected = bodyClearInflated(q, free, Vec(.2,.2,.1));
    for (int rep = 0; rep < repeats; ++rep) {
      const auto start = std::chrono::steady_clock::now();
      const bool ok = bodyClear(q, solids);
      const auto elapsed = std::chrono::steady_clock::now() - start;
      const double us = std::chrono::duration<double, std::micro>(elapsed).count();
      if (projected && !ok) throw std::runtime_error("Inconsistent protection in " + id);
      std::cout << id << ',' << rep << ',' << ok << ',' << us << ',' << projected << '\n';
    }
  }
  return std::cin.eof() && std::cout.good() ? 0 : 2;
}
