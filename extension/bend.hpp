// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "spline.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>

namespace ugp {
namespace bend {
// At a turning point, keep the current state and seek a longer moving horizon
// on the already computed graph path. A trajectory still finishes at rest.
struct Start { Vec p, v, a; };

inline void anchor(Controls &x, const Start &s, const Vec &end, double h) {
  x.col(0) = s.p-h*s.v+(h*h/3.)*s.a;
  x.col(1) = s.p-(h*h/6.)*s.a;
  x.col(2) = s.p+h*s.v+(h*h/3.)*s.a;
  x.rightCols(3).colwise() = end;
}

// Split the three difference constraints from the quadratic fitting objective.
// Project each difference onto a Euclidean ball. Residuals are used only to
// stop iterations; publication always requires independent geometric and
// derivative tests on Q, without relying on convergence.
inline bool solve(Controls &q, const Controls &guide, double h, double weight, double jerk) {
  using Mat = Eigen::MatrixXd;
  const int n = q.cols(), k = n-6;
  Mat d = Mat::Zero(3*n-6, n);
  for (int i=0; i<n-1; ++i) d.block<1,2>(i,i) << -1.,1.;
  for (int i=0; i<n-2; ++i) d.block<1,3>(n-1+i,i) << 1.,-2.,1.;
  for (int i=0; i<n-3; ++i) d.block<1,4>(2*n-3+i,i) << -1.,3.,-3.,1.;
  const Mat map = d.middleCols(3,k);
  const Mat hess = map.bottomRows(n-3).transpose()*map.bottomRows(n-3);
  // Fixed columns have no optimization variable. Work with a delta from
  // the unconstrained minimum, so that the linear objective term vanishes.
  Mat a = hess;
  a.diagonal().array() += weight;
  const Mat rhs = -map.bottomRows(n-3).transpose()*d.bottomRows(n-3)*q.transpose()
                  + weight*(guide.middleCols(3,k)-q.middleCols(3,k)).transpose();
  q.middleCols(3,k) += a.ldlt().solve(rhs).transpose();
  const auto b = bounds(q,h);
  if (b.speed<=2. && b.acceleration<=3. && b.peak_jerk<=jerk) return true;
  // Very sharp turns should use a longer duration or a shorter target.
  if (b.speed>3.4 || b.acceleration>6.5 || b.peak_jerk>30.) return false;
  const double rho=0.7;
  const Mat gain = (a + rho*map.transpose()*map).ldlt().solve(rho*map.transpose());
  const Mat initial = d*q.transpose();
  Mat z=initial, u=Mat::Zero(z.rows(),3), change(k,3);
  Eigen::VectorXd limit(z.rows());
  limit.head(n-1).setConstant(2.*h);
  limit.segment(n-1,n-2).setConstant(3.*h*h);
  limit.tail(n-3).setConstant(jerk*h*h*h);
  // A small interior bias makes it possible to stop as soon as Q is feasible.
  for (int step=0; step<32; ++step) {
    Mat y=z+u;
    for (int i=0; i<y.rows(); ++i) {
      if (map.row(i).squaredNorm()==0.) continue;
      const double maxlen=.985*limit[i], len=y.row(i).norm();
      if (len>maxlen) y.row(i) *= maxlen/len;
    }
    u += z-y;
    change.noalias() = gain*(y-u-initial);
    z.noalias() = map*change;
    z += initial;
    if (((z.rowwise().norm()-limit).array()<=1.e-10).all()) {
      q.middleCols(3,k) += change.transpose();
      return true;
    }
  }
  return false;
}

// Arc-length allocation with a start-speed dependent transition and a
// braking ramp. The endpoint and all three initial derivatives up to order
// two are imposed exactly by anchor(), independently of this approximation.
inline bool fit(const Start &s, const std::vector<Vec> &curve,
                const std::vector<double> &len, int last, const BoxFree &free,
                double jerk, Controls &out, double &dt, double min_length=1.25) {
  const double length=len[last];
  if (length<min_length) return false;
  const double ratio=std::min(1.,s.v.norm()/2.);
  const double entry=.94*(1.-ratio), exit=.94;
  const double target=length/1.97+.5*(1.-ratio)*entry+.5*exit;
  if (target<.5) return false;
  for (double factor : {1.0,1.13,1.28,1.48}) {
    const double duration=std::max(1.20,factor*target);
    const int m=std::max(7,static_cast<int>(std::round(duration/.236)));
    double h=duration/m;
    if ((s.v+.5*h*s.a).norm()>2.00000001 || (s.v-.5*h*s.a).norm()>2.00000001)
      continue;
    const double up=std::min(entry,.46*duration), down=std::min(exit,.46*duration);
    const double scaled=duration-.5*(1.-ratio)*up-.5*down;
    Controls guide(3,m+3);
    anchor(guide,s,curve[last],h);
    int at=1;
    for (int i=3;i<m;++i) {
      const double t=h*(i-1);
      const double r=(duration-t);
      double progress=t-.5*(1.-ratio)*up;
      if (t<up) progress=ratio*t+.5*(1.-ratio)*t*t/up;
      else if (r<down) progress=scaled-.5*r*r/down;
      const double arc=length*std::min(1.,std::max(0.,progress/scaled));
      while (at<last && len[at]<arc) ++at;
      const double w=(arc-len[at-1])/std::max(1.e-10,len[at]-len[at-1]);
      guide.col(i)=(1.-w)*curve[at-1]+w*curve[at];
    }
    for (double weight : {.035,.32}) {
      Controls q=guide;
      if (!solve(q,guide,h,weight,jerk)) continue;
      const auto b=bounds(q,h);
      if (b.speed>2.000001 || b.acceleration>3.000001 || b.peak_jerk>jerk+.000001) continue;
      if (!certify(q,free)) continue;
      out=q;
      dt=h;
      return true;
    }
  }
  return false;
}
}  // namespace bend
}  // namespace ugp
