// SPDX-License-Identifier: GPL-3.0-only
// Feasible active-set projection for small fixed-time B-spline problems.
#include "spline.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace ugp {
namespace {
using Mat = Eigen::MatrixXd;
using Col = Eigen::VectorXd;

Mat delta(const Mat &a) {
  return a.bottomRows(a.rows()-1) - a.topRows(a.rows()-1);
}

// Independent component intervals contained in the derivative norm ball.
// b >= |r| componentwise by construction; the old trajectory stays feasible.
// Increase all three |r_i| by the same amount t until || |r| + t1 || = R.
Mat envelope(const Mat &d, double nominal) {
  const Mat u = d.cwiseAbs();
  const double axis = std::max(nominal, u.maxCoeff());
  const double radius2 = std::max(nominal*nominal, u.rowwise().squaredNorm().maxCoeff());
  Mat lim = u;
  for (int i = 0; i < d.rows(); ++i) {
    const double s = u.row(i).sum();
    const double slack = std::max(0., radius2 - u.row(i).squaredNorm());
    const double t = (std::sqrt(s*s + 3.*slack)-s)/3.;
    lim.row(i) = (u.row(i).array()+t).min(axis);
  }
  return lim;
}

// Minimize (x-z)' H (x-z) subject to F x <= g. Rows of FH are F H^{-1}.
// A feasible origin is known. A singular/unfinished subproblem returns the
// most recent feasible iterate. The external guards validate the result again.
Col project(const Col &z, const Mat &F, const Mat &FH, const Col &g) {
  const int n = static_cast<int>(z.size()), m = static_cast<int>(F.rows());
  Col x = Col::Zero(n);
  std::vector<int> active;
  std::vector<bool> on(m, false);
  const Col residual = F*z - g;
  if (residual.maxCoeff() < 1e-12) return z;
  for (int iter = 0; iter < 6*n+20; ++iter) {
    const int k = static_cast<int>(active.size());
    Col opt = z, lambda;
    if (k) {
      Mat a(k,n), ah(k,n);
      Col rhs(k);
      for (int j = 0; j < k; ++j) {
        a.row(j) = F.row(active[j]);
        ah.row(j) = FH.row(active[j]);
        rhs[j] = residual[active[j]];
      }
      const Mat gram = ah*a.transpose();
      Eigen::LDLT<Mat> ldlt(gram);
      if (ldlt.info() != Eigen::Success || ldlt.vectorD().minCoeff() <= 1e-12) return x;
      lambda = ldlt.solve(rhs);
      opt.noalias() -= ah.transpose()*lambda;
    }
    // Travel towards the equality-constrained optimum until the first blocking face.
    const Col dx = opt-x;
    const Col slope = F*dx, slack = g-F*x;
    double step = 1.;
    int add = -1;
    for (int j = 0; j < m; ++j) {
      if (!on[j] && slope[j] > 1e-12 && slope[j]-slack[j] > 1e-12) {
        const double limit = std::max(0., slack[j])/slope[j];
        if (limit < step) { step = limit; add = j; }
      }
    }
    x += step*dx;
    if (add >= 0) {
      active.push_back(add);
      on[add] = true;
      continue;
    }
    Eigen::Index drop = 0;
    if (!k || lambda.minCoeff(&drop) >= -1e-10) return x;
    on[active[drop]] = false;
    active.erase(active.begin()+drop);
  }
  return x;
}
}  // namespace

Controls constrainedDirection(const Controls &q, double h, const Params &p,
                              const std::vector<bool> &fixed) {
  if (!(p.weight > 0. && h > 0.) || !std::isfinite(p.weight) || !std::isfinite(h) ||
      !q.allFinite()) throw std::invalid_argument("Invalid spline or weight");
  const int n = static_cast<int>(q.cols());
  if (static_cast<int>(fixed.size()) != n) throw std::invalid_argument("Mask size mismatch");
  std::vector<int> vars;
  for (int i = 3; i < n-3; ++i) if (!fixed[i]) vars.push_back(i);
  const int k = static_cast<int>(vars.size());
  Controls d = Controls::Zero(3, n);
  if (k <= 0) return d;
  Mat E = Mat::Zero(n,k);
  for (int j = 0; j < k; ++j) E(vars[j],j) = 1.;
  const Mat D1 = delta(E), D2 = delta(D1), D3 = delta(D2);
  const Mat q1 = delta(q.transpose()), q2 = delta(q1), q3 = delta(q2);
  Mat H = D3.transpose()*D3;
  H.diagonal().array() += p.weight;
  Eigen::LDLT<Mat> ldlt(H);
  if (ldlt.info() != Eigen::Success || !ldlt.isPositive()) return d;
  const Mat target = ldlt.solve(-D3.transpose()*q3);
  const Mat bv = envelope(q1, p.speed*h);
  const Mat ba = envelope(q2, p.acceleration*h*h);
  const Mat bj = envelope(q3, 0.);
  const int rows = 2*(D1.rows()+D2.rows()+D3.rows());
  Mat F(rows,k), G(rows,3);
  F << D1, -D1, D2, -D2, D3, -D3;
  G << bv-q1, bv+q1, ba-q2, ba+q2, bj-q3, bj+q3;
  const Mat FH = ldlt.solve(F.transpose()).transpose();
  for (int axis = 0; axis < 3; ++axis) {
    const Col x = project(target.col(axis), F, FH, G.col(axis).cwiseMax(0.));
    for (int j = 0; j < k; ++j) d(axis,vars[j]) = x[j];
  }
  return d;
}
}  // namespace ugp
