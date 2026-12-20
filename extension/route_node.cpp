// SPDX-License-Identifier: GPL-3.0-only
// Local-cloud guidance in front of the unmodified EGOPlannerManager.
// All positions are in world coordinates. The only map input is the sensor topic.
#include "grid.hpp"
#include "route_grid.hpp"
#include "terminal.hpp"
#include "brake.hpp"
#include <plan_manage/planner_manager.h>
#include <ego_planner/Bspline.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <chrono>
#include <memory>
#include <Eigen/Cholesky>

namespace ugp {
using ego_planner::UniformBspline;
using Clock=std::chrono::steady_clock;

class GuidedPlanner {
  struct State { Vec p, v, a; };
  struct Proposal {
    Controls q;
    Vec target;
    double h;
    const char *source;
    bool terminal = false;
  };
  ego_planner::EGOPlannerManager upstream_;
  ego_planner::PlanningVisualization::Ptr view_;
  ros::Subscriber odom_sub_,cloud_sub_,goal_sub_;
  ros::Publisher pub_;
  ros::Timer tick_;
  using Grid=RouteGrid<GridMap>;
  std::unique_ptr<Grid> map_;
  bool adaptive_=false, braking_=false;
  std::unique_ptr<TerminalCloud> terminal_;
  bool ending_=false;
  BoxFree terminal_free_;
  UniformBspline pos_,vel_,acc_;
  State odom_;
  Vec goal_,target_;
  ros::Time start_;
  double duration_=0., next_=0.;
  int count_=0, frames_=0;
  bool active_=false, have_odom_=false, smooth_=true, bend_=false;
  // Raising acceleration from 0 to 3 m/s^2 takes at least one third of a second.
  static constexpr double kJerkLimit=9.;
  Params params_;
  BoxFree free_;

  static double micros(Clock::time_point begin) {
    return std::chrono::duration<double,std::micro>(Clock::now()-begin).count();
  }

  void odom(const nav_msgs::Odometry::ConstPtr &msg) {
    auto &p=msg->pose.pose.position;
    auto &v=msg->twist.twist.linear;
    odom_={Vec(p.x,p.y,p.z),Vec(v.x,v.y,v.z),Vec::Zero()};
    have_odom_=true;
  }
  void goal(const nav_msgs::Path::ConstPtr &msg) {
    if (msg->poses.empty()) return;
    const auto &p=msg->poses.front().pose.position;
    if (p.z<-.1) return;
    goal_=Vec(p.x,p.y,1.);
    active_=true;
    next_=0.;
    view_->displayGoalPoint(goal_,Eigen::Vector4d(1.,.35,.22,1.),.30,0);
  }
  void observe(const sensor_msgs::PointCloud2::ConstPtr &msg) {
    if (msg->width==0) return;
    sensor_msgs::PointCloud2ConstIterator<float> x(*msg,"x"),y(*msg,"y"),z(*msg,"z");
    for (;x!=x.end();++x,++y,++z) {
      Vec p(*x,*y,*z);
      if (p.allFinite()) {
        map_->insert(p);
        if (terminal_) terminal_->insert(p);
      }
    }
    ++frames_;
  }
  State state(double t) {
    if (!count_) return odom_;
    const double u=std::max(0.,std::min(t,duration_));
    return {pos_.evaluateDeBoorT(u),vel_.evaluateDeBoorT(u),acc_.evaluateDeBoorT(u)};
  }

  // Fit the reference to the active position, velocity and acceleration.
  // Penalize third differences and deviation from the upstream fit.
  static Controls align(const Controls &raw,double h,const State &s,const Vec &goal,double weight) {
    const int n=raw.cols();
    Controls q=raw;
    q.col(0)=s.p-h*s.v+s.a*(h*h/3.);
    q.col(1)=s.p-s.a*(h*h/6.);
    q.col(2)=s.p+h*s.v+s.a*(h*h/3.);
    q.rightCols(3).colwise()=goal;
    if (n>6) {
      Eigen::MatrixXd d=Eigen::MatrixXd::Zero(n-3,n);
      for (int i=0;i<n-3;++i) d.block<1,4>(i,i)<<-1.,3.,-3.,1.;
      auto m=d.middleCols(3,n-6);
      Eigen::MatrixXd a=m.transpose()*m;
      a.diagonal().array()+=weight;
      Eigen::MatrixXd b=-m.transpose()*d*q.transpose();
      q.middleCols(3,n-6)+=a.ldlt().solve(b).transpose();
    }
    return q;
  }

  bool candidate(const State &s,const Vec &target,Proposal &p) {
    if ((target-s.p).norm()<.26) return false;
    if (!upstream_.reboundReplan(s.p,s.v,s.a,target,Vec::Zero(),true,false)) return false;
    auto &curve=upstream_.local_data_.position_traj_;
    double h=curve.getInterval();
    Controls raw=curve.getControlPoint();
    if (!raw.allFinite() || raw.cols()<7 || !(h>.001)) return false;
    for (double weight : {.012,.35}) {
      double interval=h;
      for (int round=0;round<6;++round) {
        const Controls q=align(raw,interval,s,target,weight);
        const auto b=bounds(q,interval);
        const double factor=std::max({b.speed/2.,std::sqrt(b.acceleration/3.),
                                      std::cbrt(b.peak_jerk/kJerkLimit)});
        if (factor <= 1.000001) {
          if (certify(q,free_)) {
            p={q,target,interval,"ego"};
            return true;
          }
          break;
        }
        interval*=std::min(1.45,1.02*factor);
        if (interval>2.2*h) break;
      }
    }
    return false;
  }

  // At a full stop, a straight, visible piece of the graph path supplies
  // a rest-to-rest cubic B-spline even when rebound optimization fails.
  bool restart(const State &s,const Vec &target,Proposal &p) {
    if (s.v.norm()>(count_ ? 1e-7 : .01) || s.a.norm()>1e-7) return false;
    const double d=(s.p-target).norm();
    if (d<.075 || !map_->segment(s.p,target)) return false;
    const int n=std::max(9,(int)std::ceil(d/.24)+6);
    Controls q(3,n);
    for (int i=0;i<n;++i) {
      double u=std::min(1.,std::max(0.,(i-2.)/(n-5.)));
      const double alpha=u*u*(3.-2.*u);
      q.col(i)=(1.-alpha)*s.p+alpha*target;
    }
    const auto b=bounds(q,1.);
    double h=std::max({b.speed/1.75,std::sqrt(b.acceleration/2.7),std::cbrt(b.peak_jerk/kJerkLimit)});
    if (!certify(q,free_)) return false;
    p={q,target,h,"restart"};
    return true;
  }

  bool propose(const State &s, Proposal &p, int &calls) {
    if (terminal_ && bend_) {
      Controls q;
      double h=0.;
      if (terminal_->fit({s.p,s.v,s.a},goal_,kJerkLimit,q,h)) {
        p={q,goal_,h,"finish",true};
        return true;
      }
    }
    const Vec *heading=bend_ ? &s.v : nullptr;
    Grid::Points path;
    if (adaptive_) {
      Grid::Comparison r;
      path=map_->compare(s.p,goal_,s.v,r);
      if (r.tested) {
        ROS_INFO("[resolution] distance=%.9g coarse=%.9g fine=%.9g changed=%d",
                 r.distance,r.coarse,r.fine,int(r.changed));
      }
    } else {
      path=map_->route(s.p,goal_,2,heading);
      if (path.empty()) path=map_->route(s.p,goal_,1,heading);
    }
    if (path.size()<2) return false;
    std::vector<double> len(path.size(),0.);
    for (size_t i=1;i<path.size();++i) len[i]=len[i-1]+(path[i]-path[i-1]).norm();
    auto before=[&](double radius) {
      return std::max(1,int(std::upper_bound(len.begin(),len.end(),radius)-len.begin())-1);
    };
    const int far=before(4.2);
    int line=far;
    while (line>0 && !map_->segment(s.p,path[line])) --line;
    std::vector<int> tested;
    for (int i : {far,before(3.),bend_ ? before(2.4) : 0,line,before(1.8)}) {
      if (i==0 || std::find(tested.begin(),tested.end(),i)!=tested.end()) continue;
      tested.push_back(i);
      ++calls;
      if (candidate(s,path[i],p)) return true;
      if (bend_ && len[i]>=1.45) {
        Controls q;
        double h=0.;
        if (bend::fit({s.p,s.v,s.a},path,len,i,free_,kJerkLimit,q,h)) {
          p={q,path[i],h,"bend"};
          return true;
        }
      }
    }
    for (int i=line;i>0;--i) if (restart(s,path[i],p)) return true;
    return false;
  }

  void publish(Proposal &out, int calls, Clock::time_point begin) {
    const auto t=Clock::now();
    const double h=out.h;
    if (smooth_) {
      const auto before=bounds(out.q,h);
      const auto r=refine(out.q,h,out.terminal ? terminal_free_ : free_,params_);
      out.q=r.q;
      ROS_INFO("[smooth] status=%s alpha=%.6g band=%.2f before=%.9g after=%.9g us=%.3f pad=%.3f",
               r.status,r.alpha,r.band,before.jerk_integral,bounds(out.q,h).jerk_integral,
               micros(t),params_.protected_pad);
    }
    ending_=out.terminal;
    target_=out.target;
    pos_=UniformBspline(out.q,3,h);
    vel_=pos_.getDerivative();
    acc_=vel_.getDerivative();
    duration_=pos_.getTimeSum();
    ego_planner::Bspline msg;
    msg.order=3;
    msg.traj_id=++count_;
    for (int i=0;i<out.q.cols();++i) {
      geometry_msgs::Point pt;
      pt.x=out.q(0,i); pt.y=out.q(1,i); pt.z=out.q(2,i);
      msg.pos_pts.push_back(pt);
    }
    const auto knots=pos_.getKnot();
    msg.knots.assign(knots.data(),knots.data()+knots.size());
    ROS_INFO("[route] id=%d src=%s calls=%d frames=%d seen=%d us=%.3f",
             count_,out.source,calls,frames_,map_->seen,micros(begin));
    start_=msg.start_time=ros::Time::now();
    pub_.publish(msg);
    view_->displayOptimalList(out.q,0);
    next_=start_.toSec()+(bend_ ? .50 : .65);
  }

  void tick(const ros::TimerEvent &) {
    if (!active_ || !have_odom_ || !frames_) return;
    const auto now=ros::Time::now();
    const double t=count_ ? (now-start_).toSec() : 0.;
    const bool done=count_ && t>=duration_;
    const bool last=count_ && (target_-goal_).norm()<.02;
    if (last && done) {active_=false;return;}
    bool danger=false;
    if (count_ && !done) {
      for (double u=t+.03;u<std::min(duration_,t+1.15);u+=.03) {
        Vec cur=pos_.evaluateDeBoorT(u);
        if (!(ending_ ? terminal_free_ : free_)(cur,cur)) {danger=true;break;}
      }
    }
    if (!danger && (last || now.toSec()<next_)) return;
    const auto begin=Clock::now();
    const State s=state(t);
    Proposal out;
    int calls=0;
    if (propose(s,out,calls)) {
      publish(out,calls,begin);
      return;
    }
    if (danger && braking_ && brake::fit({s.p,s.v,s.a},free_,kJerkLimit,out.q,out.h)) {
      out.target=out.q.rightCols(1);
      out.source="brake";
      publish(out,calls,begin);
      return;
    }
    next_=now.toSec()+.18;
    ROS_INFO("[route-wait] calls=%d danger=%d speed=%.4f us=%.3f",
             calls,int(danger),s.v.norm(),micros(begin));
  }
 public:
  GuidedPlanner(ros::NodeHandle &nh) {
    view_.reset(new ego_planner::PlanningVisualization(nh));
    upstream_.initPlanModules(nh,view_);
    const double inflation=nh.param("grid_map/obstacles_inflation",.322);
    const bool envelope=nh.param("ugp/envelope",false);
    const bool layered=nh.param("ugp/layered",false);
    map_.reset(new Grid(*upstream_.grid_map_,inflation,envelope,layered));
    braking_=layered;
    if (layered) {
      nh.setParam("ugp/active_layer",VerticalLayers::step());
      nh.setParam("ugp/active_braking",braking_);
      ROS_INFO("[layers] height=%.3f",VerticalLayers::step());
    }
    if (envelope) {
      nh.setParam("ugp/active_horizontal",.442);
      nh.setParam("ugp/active_vertical",.18);
      ROS_INFO("[envelope] horizontal=0.442 vertical=0.180");
    }
    free_=[this](const Vec &a,const Vec &b){return map_->freeBox(a,b);};
    smooth_=nh.param("ugp/smooth",true);
    bend_=nh.param("ugp/bend",false);
    adaptive_=bend_ && nh.param("ugp/adaptive",false);
    if (bend_ && nh.param("ugp/terminal",false)) {
      Vec origin,size;
      upstream_.grid_map_->getRegion(origin,size);
      terminal_.reset(new TerminalCloud(origin,size));
      terminal_free_=[this](const Vec &a,const Vec &b){return terminal_->free(a,b);};
    }
    params_.protected_pad=nh.param("ugp/protected_padding",.03);
    odom_sub_=nh.subscribe("/odom_world",1,&GuidedPlanner::odom,this);
    goal_sub_=nh.subscribe("/waypoint_generator/waypoints",1,&GuidedPlanner::goal,this);
    cloud_sub_=nh.subscribe("/pcl_render_node/cloud",2,&GuidedPlanner::observe,this);
    pub_=nh.advertise<ego_planner::Bspline>("/planning/bspline",10);
    tick_=nh.createTimer(ros::Duration(.05),&GuidedPlanner::tick,this);
  }
};
}  // namespace ugp

int main(int argc,char **argv) {
  ros::init(argc,argv,"ego_route_node");
  ros::NodeHandle nh("~");
  ugp::GuidedPlanner planner(nh);
  ros::spin();
  return 0;
}
