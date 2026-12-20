// SPDX-License-Identifier: GPL-3.0-only
#include "spline.hpp"
#include <cmath>
#include <iostream>
#include <random>
#include <stdexcept>

using namespace ugp;

static int checks = 0;
static void expect(bool value, const char *name) {
  if (!value) throw std::runtime_error(name);
  ++checks;
}

int main() {
  const BoxFree clear = [](const Vec &, const Vec &) { return true; };
  Controls line(3, 15);
  for (int i = 0; i < line.cols(); ++i) line.col(i) = Vec(0.25*i, 0, 1);
  expect(bounds(line, 0.25).jerk_integral == 0, "constant velocity");
  expect(refine(line, 0.25, clear, Params()).alpha == 0, "do not perturb straight lines");
  Controls q = line;
  q(1, 7) += 0.12;
  const auto b0 = bounds(q, 0.25);
  expect(std::abs(b0.jerk_integral - 20*0.12*0.12/std::pow(0.25, 5)) < 1e-9,
         "analytic stencil integral");
  expect(std::abs(bounds(q, 0.5).jerk_integral * 32 - b0.jerk_integral) < 1e-9,
         "time scaling");
  const auto r = refine(q, 0.25, clear, Params());
  expect(r.alpha > 0 && r.shift <= 0.30 + 1e-12, "step bound");
  expect(r.q.leftCols(3) == q.leftCols(3) && r.q.rightCols(3) == q.rightCols(3),
         "endpoint state");
  expect(bounds(r.q, 0.25).jerk_integral < b0.jerk_integral, "smoothing");
  expect(certify(r.q, clear, 0.20), "free path");
  const auto blocked = [](const Vec &lo, const Vec &hi) {
    return hi.x() < 1.771 || lo.x() > 1.7711;
  };
  expect(!certify(q, blocked), "thin wall between knots");
  expect(refine(q, 0.25, blocked, Params()).q == q, "retain uncertified input");
  const auto band = [](const Vec &, const Vec &hi) { return hi.y() < 0.13; };
  expect(std::abs(clearanceBand(line, band) - 0.1) < 1e-12, "discrete band");
  // Positive penalty makes the finite-difference residual orthogonal to free variables
  // after adding the displacement term. Check this with an independent directional test.
  const auto d = direction(q, 0.03);
  auto loss = [&](const Controls &x) {
    return bounds(q + x, 1.).jerk_integral + 0.03 * x.squaredNorm();
  };
  for (int i = 3; i < q.cols() - 3; ++i) {
    for (int k = 0; k < 3; ++k) {
      auto a = d;
      a(k, i) += 1e-6;
      auto b = d;
      b(k, i) -= 1e-6;
      expect(std::abs(loss(a) - loss(b)) < 1e-13, "normal equations");
    }
  }
  const auto translated = refine(q.colwise() + Vec(-2.0, 0.2, 3.0), 0.25, clear, Params());
  expect((translated.q - (r.q.colwise() + Vec(-2.0, 0.2, 3.0))).norm() < 1e-9,
         "translation invariance");
  expect(!certify(q, clear, -1.0), "negative pad");
  expect(direction(q.leftCols(6), 0.03).isZero(), "no interior degrees of freedom");
  bool invalid = false;
  try { bounds(line, 0.); } catch (const std::invalid_argument &) { invalid = true; }
  expect(invalid, "invalid interval");
  std::mt19937 rng(1701);
  std::normal_distribution<double> noise(0., 0.035);
  int improved = 0;
  for (int rep = 0; rep < 120; ++rep) {
    const int count = 10 + rep%27;
    Controls test(3, count);
    for (int col = 0; col < count; ++col)
      test.col(col) = Vec(0.28*col + noise(rng), noise(rng), 1.0 + noise(rng));
    const auto fence = [](const Vec &lo, const Vec &hi) {
      return hi.x() < 1.3 || lo.x() > 1.7 || hi.y() < 0.185;
    };
    const double h = 0.12 + 0.02*(rep%6);
    const Params params;
    const auto sol = refine(test, h, fence, params);
    const Bounds a = bounds(test, h), b = bounds(sol.q, h);
    expect(sol.q.leftCols(3) == test.leftCols(3) && sol.q.rightCols(3) == test.rightCols(3),
           "invariant end jets");
    expect(b.jerk_integral <= a.jerk_integral + 1e-6 && b.peak_jerk <= a.peak_jerk + 1e-8,
           "jerk monotonicity");
    expect(b.speed <= std::max(a.speed,2.) + 1e-8 && b.acceleration <= std::max(a.acceleration,3.) + 1e-8,
           "derivative control norm guards");
    expect(b.speed_axis <= std::max(a.speed_axis,2.) + 1e-8 &&
           b.acceleration_axis <= std::max(a.acceleration_axis,3.) + 1e-8,
           "derivative control component guards");
    expect(clearanceBand(sol.q, fence) >= clearanceBand(test, fence), "nondecreasing band");
    bool protected_spans = true;
    for (int j = 0; j+3 < count; ++j) {
      if (test.middleCols(j,4) == sol.q.middleCols(j,4)) continue;
      protected_spans &= certify(sol.q.middleCols(j,4), fence, params.protected_pad);
      protected_spans &= certify(test.middleCols(j,4), fence, params.protected_pad);
    }
    expect(protected_spans, "near-obstacle support unchanged");
    improved += (sol.alpha > 0.);
  }
  expect(improved >= 80, "nontrivial improvement on noisy curves");
  std::cout << checks << " numerical and collision checks passed.\n";
}
