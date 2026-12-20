// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "spline.hpp"
#include "layers.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <unordered_set>
#include <stdexcept>
#include <vector>

namespace ugp {

// Short-range observations are accumulated once per cell. A vertical column
// fits in one machine word for the 3 m and 4 m high experimental maps.
template <typename Occupancy>
class RouteGrid {
 public:
  using Index = Eigen::Vector3i;
  using Points = std::vector<Vec>;
  explicit RouteGrid(Occupancy &map, double radius, bool envelope=false, bool layered=false)
      : grid_(map), envelope_(envelope), layered_(layered) {
    Vec size;
    grid_.getRegion(origin_, size);
    cell_ = grid_.getResolution();
    n_ = (size / cell_).array().round().cast<int>();
    if (n_.z() > 56 || n_.z() < 12 || cell_ < .099 || cell_ > .101)
      throw std::invalid_argument("Guidance expects 0.1 m resolution, 12-56 vertical layers");
    pad_ = std::max(1, static_cast<int>(std::ceil(radius / cell_)));
    const int columns = n_.x()*n_.y();
    const int count = columns*n_.z();
    if (envelope_) observed_.reserve(75000);
    if (layered_) {
      if (!envelope_ || std::abs(cell_-.1)>1.e-9)
        throw std::invalid_argument("Vertical layers require the 10 cm envelope grid");
      layers_.init(columns,origin_.z(),n_.z());
    }
    raw_.resize(columns);
    blocked_.resize(columns);
    near_.resize(columns);
    nodes_.resize(count);
    // Keep reference trajectories above the ground and below the virtual ceiling.
    for (int i=0;i<n_.x();++i)
      for (int j=0;j<n_.y();++j) {
        int a=i*n_.y()+j;
        uint64_t walls=0;
        for (int k=0;k<n_.z();++k) {
          const double z=origin_.z()+(k+.5)*cell_;
          if (z < .21 || z >= size.z()-.50) walls |= bit(k);
        }
        if (layered_) {
          for (int k=0;k<n_.z();++k) if (walls & bit(k))
            layers_.insert(a,{20*k,20*k+19});
        }
        write(a,walls);
        near_[a] = (walls<<1) | (walls>>1);
      }
  }

  void insert(const Vec &p) {
    if (!p.allFinite()) return;
    if (envelope_) {
      insertEnvelope(p);
      return;
    }
    Index u;
    grid_.posToIndex(p,u);
    if (!insideXY(u) || u.z() < -2 || u.z() >= n_.z()+2) return;
    auto &raw=raw_[column(u)];
    if (raw & bit(u.z()+2)) return;
    raw |= bit(u.z()+2);
    ++seen;
    const auto hard=band(u.z()-2,u.z()+2), soft=band(u.z()-3,u.z()+3);
    for (int dx=-pad_-2;dx<=pad_+2;++dx) {
      const int x=u.x()+dx;
      if (x<0 || x>=n_.x()) continue;
      for (int dy=-pad_-2;dy<=pad_+2;++dy) {
        const int y=u.y()+dy;
        if (y<0 || y>=n_.y()) continue;
        const int col=x*n_.y()+y;
        near_[col] |= soft;
        if (std::abs(dx)<=pad_ && std::abs(dy)<=pad_) write(col,hard);
      }
    }
  }

  bool freeBox(const Vec &lo, const Vec &hi) const {
    Index u,v;
    const Vec eps=Vec::Constant(1e-8);
    grid_.posToIndex(lo-eps,u);
    grid_.posToIndex(hi+eps,v);
    if (!layered_) return clear(u,v);
    if (!insideXY(u) || !insideXY(v) || u.z()<0 || v.z()>=n_.z()) return false;
    // The search only tests the bands touching a node's height. Candidate
    // certification and the look-ahead always cover the whole query box.
    const auto r=layers_.range(lo.z(),hi.z());
    for (int i=u.x();i<=v.x();++i)
      for (int j=u.y();j<=v.y();++j)
        if (!layers_.clear(i*n_.y()+j,r)) return false;
    return true;
  }

  bool segment(const Vec &a, const Vec &b) const {
    int n = std::max(1,(int)std::ceil((a-b).norm()/.06));
    Vec prev=a;
    for (int i=1;i<=n;++i) {
      Vec next=a+(b-a)*(double(i)/n);
      if (!freeBox(prev.cwiseMin(next),prev.cwiseMax(next))) return false;
      prev=next;
    }
    return true;
  }

  // Search only for guidance. Unknown cells can be explored. A candidate
  // is separately certified against all occupied cells before publication.
  Points route(const Vec &start,const Vec &goal,int stride=2,const Vec *velocity=nullptr,
               int pop_limit=45000, int *popped=nullptr) {
    Index from,to;
    grid_.posToIndex(start,from);
    grid_.posToIndex(goal,to);
    if (!clear(from,from) || !clear(to,to)) return {};
    struct Pending {
      double f,g;
      int id;
      bool operator<(const Pending &b) const {
        return f == b.f ? id>b.id : f>b.f;
      }
    };
    std::priority_queue<Pending> q;
    ++stamp_;
    const int root=key(from);
    nodes_[root]={stamp_,-1,0.};
    q.push({0.,0.,root});
    int expanded=0;
    const double speed=velocity ? velocity->norm() : 0.;
    const double heuristic=velocity ? 1.19 : 1.32;
    while (!q.empty() && ++expanded<=pop_limit) {
      if (popped) *popped=expanded;
      Pending top=q.top();
      q.pop();
      if (top.g > nodes_[top.id].g+1e-8) continue;
      const Index u=unpack(top.id);
      if ((u-to).cwiseAbs().maxCoeff()<=stride && clear(u.cwiseMin(to),u.cwiseMax(to))) {
        Points path;
        path.push_back(goal);
        int at=top.id;
        while (at!=root) {
          Vec center;
          grid_.indexToPos(unpack(at),center);
          if ((center-path.back()).norm()>.03) path.push_back(center);
          at=nodes_[at].parent;
        }
        path.push_back(start);
        std::reverse(path.begin(),path.end());
        return path;
      }
      Vec incoming=Vec::Zero();
      if (velocity) {
        const int parent=nodes_[top.id].parent;
        if (parent>=0) incoming=(u-unpack(parent)).template cast<double>().normalized();
        else if (speed>.1) incoming=(*velocity)/speed;
      }
      for (int dx=-1;dx<=1;++dx)
        for (int dy=-1;dy<=1;++dy)
          for (int dz=-1;dz<=1;++dz) {
            if (!dx && !dy && !dz) continue;
            const Index v=u+stride*Index(dx,dy,dz);
            if (!clear(u.cwiseMin(v),u.cwiseMax(v))) continue;
            const int id=key(v);
            auto &node=nodes_[id];
            const double cost=std::sqrt(dx*dx+dy*dy+(velocity ? 2.1 : 1.18)*dz*dz)*stride;
            const bool close=(near_[column(v)]&bit(v.z()))!=0;
            double g=top.g+cost*(close ? (velocity ? 1.52 : 1.08) : 1.);
            if (velocity) {
              const double turn=1.-incoming.dot(Vec(dx,dy,dz).normalized());
              g += (top.id==root ? (1.6*speed) : .52)*turn*stride;
            }
            if (node.stamp==stamp_ && node.g<=g+1.e-8) continue;
            node={stamp_,top.id,g};
            q.push({g+heuristic*(to-v).cast<double>().norm(),g,id});
          }
    }
    return {};
  }

  struct Comparison {
    double distance=0., coarse=0., fine=0.;
    bool tested=false, changed=false;
  };

  static double length(const Points &p) {
    double total=0.;
    for(size_t i=1;i<p.size();++i) total+=(p[i]-p[i-1]).norm();
    return total;
  }

  // Keep the original fallback on disconnection. Also compare both step
  // lengths when the coarse graph forces a pronounced local detour.
  Points compare(const Vec &start,const Vec &goal,const Vec &velocity,Comparison &r) {
    auto path=route(start,goal,2,&velocity);
    if (path.empty()) return route(start,goal,1,&velocity);
    r.distance=(goal-start).norm();
    r.coarse=length(path);
    if (r.distance>12. || r.coarse<1.45*r.distance || r.coarse<r.distance+1.) return path;
    r.tested=true;
    auto fine=route(start,goal,1,&velocity);
    r.fine=length(fine);
    if (fine.size()>=2 && r.fine<=.9*r.coarse) {
      r.changed=true;
      return fine;
    }
    return path;
  }

  int seen=0;
 private:
  // Distance between each candidate cell and the observed cube. First
  // handle the vertical interval, then the horizontal circular section.
  // A 1 mm enlargement accounts for repeated points with the same key.
  void insertEnvelope(const Vec &p) {
    Index u;
    grid_.posToIndex(p,u);
    if (!insideXY(u) || u.z() < -4 || u.z() >= n_.z()+4) return;
    const Index mm=((p-origin_+Vec::Ones())*1000.).array().floor().cast<int>();
    const uint64_t key=(uint64_t(mm.x())<<40)|(uint64_t(mm.y())<<20)|uint64_t(mm.z());
    if (!observed_.insert(key).second) return;
    ++seen;
    constexpr double radius=.322+.12, zlimit=.18, half=.051;
    const Vec delta=origin_+cell_*(u.cast<double>()+Vec::Constant(.5))-p;
    const double span=.5*cell_+half;
    // A search node lies on a boundary of the two central sublayers.
    // Both must be clear. XY separation and the vehicle remain unchanged.
    const double band_z=layered_ ? VerticalLayers::step()+half : span;
    const auto r=layered_ ? layers_.range(p.z()-half-zlimit,p.z()+half+zlimit)
                          : VerticalLayers::Range{0,-1};
    uint64_t hard=0;
    for (int j=-4;j<=4;++j) {
      const int k=u.z()+j;
      if (k>=0 && k<n_.z() && std::abs(delta.z()+j*cell_)<=band_z+zlimit+1.e-9)
        hard |= bit(k);
    }
    if (!hard && r.first>r.last) return;
    const auto soft=band(u.z()-3,u.z()+3);
    for (int i=-6;i<=6;++i) {
      const int x=u.x()+i;
      if (x<0 || x>=n_.x()) continue;
      const double dx=std::max(0.,std::abs(delta.x()+i*cell_)-span);
      for (int j=-6;j<=6;++j) {
        const int y=u.y()+j;
        if (y<0 || y>=n_.y()) continue;
        const int col=x*n_.y()+y;
        near_[col] |= soft;
        const double dy=std::max(0.,std::abs(delta.y()+j*cell_)-span);
        if (dx*dx+dy*dy<=radius*radius+1.e-9) {
          if (layered_) layers_.insert(col,r);
          write(col,hard);
        }
      }
    }
  }
  struct SearchNode { int stamp=0, parent=-1; double g=0.; };
  static uint64_t bit(int k) { return uint64_t(1)<<k; }
  uint64_t band(int lo,int hi) const {
    const int a=std::max(0,lo), b=std::min(n_.z()-1,hi);
    return a>b ? 0 : bit(b+1)-bit(a);
  }
  bool insideXY(const Index &u) const {
    return u.x()>=0 && u.y()>=0 && u.x()<n_.x() && u.y()<n_.y();
  }
  int column(const Index &u) const {return u.x()*n_.y()+u.y();}
  int key(const Index &u) const {return column(u)*n_.z()+u.z();}
  Index unpack(int v) const {
    return Index(v/(n_.y()*n_.z()),(v/n_.z())%n_.y(),v%n_.z());
  }
  bool clear(const Index &a,const Index &b) const {
    if (a.x()<0 || a.y()<0 || a.z()<0 || b.x()>=n_.x() || b.y()>=n_.y() || b.z()>=n_.z())
      return false;
    const uint64_t mask=band(a.z(),b.z());
    for (int i=a.x();i<=b.x();++i)
      for (int j=a.y();j<=b.y();++j)
        if (blocked_[i*n_.y()+j] & mask) return false;
    return true;
  }
  void write(int col,uint64_t mask) {
    uint64_t extra=mask & ~blocked_[col];
    blocked_[col] |= mask;
    while (extra) {
      const int k=__builtin_ctzll(extra);
      Vec p;
      grid_.indexToPos(Index(col/n_.y(),col%n_.y(),k),p);
      grid_.setOccupied(p);
      extra &= extra-1;
    }
  }
  Occupancy &grid_;
  bool envelope_,layered_;
  VerticalLayers layers_;
  std::unordered_set<uint64_t> observed_;
  Vec origin_;
  Index n_;
  int pad_,stamp_=0;
  double cell_;
  std::vector<uint64_t> raw_, blocked_, near_;
  std::vector<SearchNode> nodes_;
};
}  // namespace ugp
