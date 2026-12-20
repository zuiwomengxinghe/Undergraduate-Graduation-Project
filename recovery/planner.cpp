// SPDX-License-Identifier: GPL-3.0-only
#include "planner.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>

namespace ugp {
namespace recovery {
namespace {
using Route = std::vector<Vec>;
using Index = Eigen::Vector3i;
constexpr int kBudget = 50000;

// Intersect the outside of the map as well as all occupied voxels. Full
// boxes, including their boundaries, must be free for any accepted edge.
bool clear(const BoxFree &free, const Vec &a, const Vec &b, double pad) {
  return free(a.cwiseMin(b).array() - pad, a.cwiseMax(b).array() + pad);
}

bool visible(const BoxFree &free, const Vec &a, const Vec &b, double pad, int depth = 10) {
  if (clear(free, a, b, pad)) return true;
  if (!depth) return false;
  const Vec mid = .5 * (a + b);
  return clear(free, mid, mid, pad) &&
         visible(free, a, mid, pad, depth - 1) && visible(free, mid, b, pad, depth - 1);
}

struct Entry {
  double f, g;
  int id;
  bool operator<(const Entry &other) const {
    if (f != other.f) return f > other.f;
    if (g != other.g) return g < other.g;
    return id > other.id;
  }
};

// A weighted A* search on a start-anchored lattice. The end is attached by
// an explicit collision-checked edge, without snapping either endpoint.
Route search(const Problem &p, const BoxFree &free, double pitch, double pad, int &expanded) {
  if (!clear(free, p.start, p.start, pad) || !clear(free, p.goal, p.goal, pad)) return {};
  if (visible(free, p.start, p.goal, pad)) return {p.start, p.goal};
  const Index orig = ((p.start - p.lower) / pitch).array().floor().cast<int>();
  const Index dims = orig + ((p.upper - p.start) / pitch).array().floor().cast<int>().matrix()
                    + Index::Ones();
  if (dims.cast<double>().prod() > 4000000.) return {};
  const auto id = [&](const Index &i) { return (i.x()*dims.y() + i.y())*dims.z() + i.z(); };
  const auto at = [&](int k) {
    return Index(k / (dims.y()*dims.z()), (k/dims.z()) % dims.y(), k % dims.z());
  };
  const auto pos = [&](const Index &i) -> Vec { return p.start + pitch*(i-orig).cast<double>(); };
  const int count = dims.prod(), first = id(orig);
  std::vector<double> cost(count, std::numeric_limits<double>::infinity());
  std::vector<int> parent(count, -1);
  std::vector<bool> closed(count, false);
  std::priority_queue<Entry> queue;
  cost[first] = 0.;
  queue.push({0., 0., first});
  for (int iter = 0; !queue.empty() && iter < kBudget;) {
    const auto cur = queue.top();
    queue.pop();
    if (closed[cur.id]) continue;
    closed[cur.id] = true;
    ++expanded;
    ++iter;
    const Index i = at(cur.id);
    const Vec x = pos(i);
    if ((x - p.goal).norm() <= 1.8*pitch && visible(free, x, p.goal, pad)) {
      Route points{p.goal};
      for (int k = cur.id; k != -1; k = parent[k]) {
        if ((pos(at(k)) - points.back()).norm() > 1.e-10) points.emplace_back(pos(at(k)));
      }
      std::reverse(points.begin(), points.end());
      Route short_path{points.front()};
      for (size_t a = 0; a + 1 < points.size();) {
        size_t b = points.size() - 1;
        while (b > a + 1 && !visible(free, points[a], points[b], pad)) --b;
        short_path.emplace_back(points[b]);
        a = b;
      }
      return short_path;
    }
    for (int dx = -1; dx <= 1; ++dx)
      for (int dy = -1; dy <= 1; ++dy)
        for (int dz = -1; dz <= 1; ++dz) {
          const Index shift(dx, dy, dz);
          const Index next = i + shift;
          if ((next.array() < 0).any() || (next.array() >= dims.array()).any()) continue;
          const int k = id(next);
          if (closed[k]) continue;
          const double g = cur.g + pitch*std::sqrt(shift.squaredNorm());
          if (g >= cost[k] - 1.e-12) continue;
          const Vec y = pos(next);
          if (!clear(free, x, y, pad)) continue;
          cost[k] = g;
          parent[k] = cur.id;
          queue.push({g + 1.20*(y - p.goal).norm(), g, k});
        }
  }
  return {};
}

// The normalized trapezoidal speed profile leaves room to start and stop.
double progress(double u) {
  constexpr double r = .20;
  if (u < r) return u*u/(2*r*(1.-r));
  if (u > 1.-r) return 1. - (1.-u)*(1.-u)/(2*r*(1.-r));
  return (u-.5*r)/(1.-r);
}

// Distribute more knot spans near sharp bends. The extra density is a
// triangular kernel of radius 1 m scaled by the change of tangent direction.
// Use the largest contribution at each location to avoid double counting.
std::vector<double> guideDistances(const Route &route, const std::vector<double> &length, int m) {
  std::vector<double> bend(length.size());
  for (size_t b = 1; b+1 < length.size(); ++b) {
    const Vec u = (route[b]-route[b-1]).normalized();
    const Vec v = (route[b+1]-route[b]).normalized();
    bend[b] = .4*(v-u).norm();
  }
  const int subdivisions = 4*m;
  std::vector<double> mass(subdivisions+1, 0.);
  for (int b = 1; b <= subdivisions; ++b) {
    const double x = length.back()*(b-.5)/subdivisions;
    double density = 1.;
    for (size_t i = 1; i+1 < length.size(); ++i) {
      const double distance = std::abs(x-length[i]);
      density = std::max(density, 1.+bend[i]*(1.-std::min(1., distance)));
    }
    mass[b] = mass[b-1] + density;
  }
  std::vector<double> samples;
  size_t bin = 1;
  for (int j = 2; j < m-1; ++j) {
    const double target = progress(double(j)/m)*mass.back();
    while (bin+1 < mass.size() && mass[bin] < target) ++bin;
    const double f = (target-mass[bin-1])/(mass[bin]-mass[bin-1]);
    samples.push_back(length.back()*(bin-1+f)/subdivisions);
  }
  return samples;
}

bool fit(const Problem &p, const BoxFree &free, const Route &route,
         double spacing, double weight, Plan &result) {
  ++result.fits;
  std::vector<double> length{0.};
  for (size_t j = 1; j < route.size(); ++j)
    length.push_back(length.back() + (route[j]-route[j-1]).norm());
  const int m = std::max(8, static_cast<int>(std::ceil(length.back()/spacing)));
  if (m > 256) return false;
  Controls fixed = Controls::Zero(3, m+3), linear = fixed;
  fixed.leftCols(3).colwise() = p.start;
  fixed.rightCols(3).colwise() = p.goal;
  linear.col(0) = -p.velocity;
  linear.col(2) = p.velocity;
  size_t k = 1;
  int col = 3;
  for (double s : guideDistances(route, length, m)) {
    while (k+1 < length.size() && length[k] < s) ++k;
    const double t = (s - length[k-1]) / std::max(1.e-12, length[k] - length[k-1]);
    fixed.col(col++) = (1.-t)*route[k-1] + t*route[k];
  }
  // Minimize ||D3 Q||^2 + w ||Q - reference||^2 over the interior.
  // The optimum is affine in h. This preserves the prescribed initial
  // velocity even when the knot interval changes, without repeated solves.
  fixed += direction(fixed, weight);
  linear += direction(linear, weight);
  double h = std::max(.02, length.back()/(p.max_speed*m));
  for (int step = 0; step < 24; ++step) {
    const Controls q = fixed + h*linear;
    const Bounds b = bounds(q, h);
    const double scale = std::max({b.speed/p.max_speed, std::sqrt(b.acceleration/p.max_acc),
                                   std::cbrt(b.peak_jerk/p.max_jerk)});
    if (scale <= 1.) {
      if (!certify(q, free, p.protection)) return false;
      result.q = q;
      result.h = h;
      result.weight = weight;
      result.waypoints = route;
      return true;
    }
    h *= scale*1.002;
  }
  return false;
}
}  // namespace

Plan solve(const Problem &p, const BoxFree &occupancy) {
  Plan result;
  if (!occupancy || !p.start.allFinite() || !p.goal.allFinite() || !p.velocity.allFinite() ||
      !p.lower.allFinite() || !p.upper.allFinite() || (p.upper.array() <= p.lower.array()).any() ||
      ((p.upper-p.lower).array() > 10000.).any() ||
      !std::isfinite(p.max_speed + p.max_acc + p.max_jerk + p.protection) ||
      !(p.max_speed > 0. && p.max_acc > 0. && p.max_jerk > 0. && p.protection >= 0.))
    throw std::invalid_argument("Invalid recovery problem");
  const BoxFree free = [&](const Vec &a, const Vec &b) {
    return (a.array() > p.lower.array()).all() && (b.array() < p.upper.array()).all() &&
           occupancy(a, b);
  };
  for (const auto &point : {p.start, p.goal}) {
    if ((point.array() <= p.lower.array()).any() || (point.array() >= p.upper.array()).any() ||
        !clear(free, point, point, p.protection)) {
      result.status = "endpoint_blocked";
      return result;
    }
  }
  if (p.velocity.norm() > p.max_speed) {
    result.status = "initial_speed";
    return result;
  }
  // Prefer generous clearance to make room for corner rounding. Only the
  // reference route changes when this guide corridor must be narrowed.
  for (const auto &stage : {std::pair<double, double>{.25, .10}, {.20, .08}, {.10, .04}}) {
    ++result.searches;
    result.pitch = stage.first;
    result.route_pad = p.protection + stage.second;
    Route route = search(p, free, result.pitch, result.route_pad, result.expanded);
    if (route.empty()) continue;
    for (const auto &tune : {std::pair<double, double>{.30, .003}, {.30, .01}, {.30, .03},
                             {.30, .10}, {.25, .20}, {.18, 1.}, {.12, 5.}}) {
      if (fit(p, free, route, tune.first, tune.second, result)) {
        result.status = "recovered";
        return result;
      }
    }
  }
  result.status = result.fits ? "no_certified_fit" : "no_guide";
  return result;
}
}  // namespace recovery
}  // namespace ugp
