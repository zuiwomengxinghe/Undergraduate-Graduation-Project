// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "bend.hpp"

namespace ugp {
namespace brake {

// Piecewise linear acceleration: a -> b, hold b, then b -> 0. Times are
// integer multiples of one control period. Solve b from integral a dt = -v.
// The terminal position is free. All candidate curves use the same bounds
// and full-span geometric certificate as the other branches.
inline bool fit(const bend::Start &s,const BoxFree &free,double jerk,Controls &q,double &h) {
  if (!s.p.allFinite() || !s.v.allFinite() || !s.a.allFinite() ||
      !std::isfinite(jerk) || jerk<=0. || s.a.norm()>3.000005 ||
      s.v.norm()>2.000003 || !free(s.p,s.p)) return false;
  constexpr double dt=.05;
  int tested=0;
  for (int n=3;n<=36;++n) {
    for (int first=1;first<n;++first) {
      for (int last=1;first+last<=n;++last) {
        const double t1=first*dt,t3=last*dt,t2=(n-first-last)*dt;
        const Vec b=-(s.v+.5*t1*s.a)/(.5*t1+t2+.5*t3);
        if (b.norm()>3. || (b-s.a).norm()>jerk*t1 || b.norm()>jerk*t3) continue;
        Controls c(3,n+3);
        bend::anchor(c,s,s.p,dt);
        for (int i=1;i<=n;++i) {
          Vec a=b;
          if (i<first) a=s.a+(double(i)/first)*(b-s.a);
          if (i>n-last) a=(double(n-i)/last)*b;
          c.col(i+2)=2.*c.col(i+1)-c.col(i)+dt*dt*a;
        }
        const Vec stop=c.col(n);
        c.rightCols(3).colwise()=stop;
        const auto lim=bounds(c,dt);
        if (lim.speed>2.000002 || lim.acceleration>3.000003 || lim.peak_jerk>jerk+1.e-6)
          continue;
        if (certify(c,free)) {
          h=dt;
          q=c;
          return true;
        }
        // Bound the work in a callback if the newly sensed surface is too close.
        if (++tested>=32) return false;
      }
    }
  }
  return false;
}

}  // namespace brake
}  // namespace ugp
