#include <cstdlib>
#include <fstream>
#include <nav2_mppi_controller/critics/goal_angle_critic.hpp>
#include "critics.hpp"
#include <opencv2/imgproc.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2/utils.hpp>

namespace mppi::critics {
namespace {
// Offline comparison at the same inputs. Frozen V2B GoalAngle parameters.
struct AngleReference : GoalAngleCritic {
  AngleReference() {
    enabled_=true;
    threshold_to_consider_=.5f;
    weight_=2.8f;
    power_=1;
    symmetric_yaw_tolerance_=false;
  }
};
void traceProgress(CriticData & d, double t, const std::vector<double> & delta,
                   size_t improving, double weight, double maximum) {
  static std::ofstream out("/episode/progress.csv", std::ios::app);
  if (!out) return;
  auto isolated=xt::xtensor<float,1>::from_shape({d.costs.size()});
  isolated.fill(0.f);
  CriticData copy{d.state,d.trajectories,d.path,d.goal,isolated,d.model_dt,
      d.fail_flag,d.goal_checker,d.motion_model,d.path_pts_valid,d.furthest_reached_path_point};
  AngleReference reference;
  reference.score(copy);
  const bool applied=improving!=0;
  size_t count=0;
  double sum=0, angleSum=0;
  double minimum=maximum, low=1e9, high=0;
  for (size_t i=0;i<delta.size();++i) {
    if (delta[i]<0) continue;
    ++count;
    sum+=weight*delta[i];
    angleSum+=isolated(i);
    minimum=std::min(minimum,delta[i]);
    low=std::min(low,double(isolated(i)));
    high=std::max(high,double(isolated(i)));
  }
  out.precision(12);
  out<<t<<","<<applied<<","<<count<<","<<delta.size()<<","<<(applied?weight*minimum:0)
     <<","<<(applied?weight*maximum:0)<<","<<(count?low:0)<<","<<high
     <<","<<improving<<","<<(applied?sum/count:0)<<","<<(count?angleSum/count:0)<<std::endl;
}
using Map = nav2_costmap_2d::Costmap2D;
double wrap(double a) {return std::remainder(a,2*M_PI);}
double sq(double a) {return a*a;}

// Distance to obstacle cell centres. Unknown cells also bound usable space.
struct Field {
  Map & map;
  cv::Mat dist;
  double res;
  explicit Field(Map & m): map(m),res(m.getResolution()) {
    cv::Mat raw(m.getSizeInCellsY(),m.getSizeInCellsX(),CV_8U,m.getCharMap()), free;
    cv::compare(raw,254,free,cv::CMP_LT);
    cv::distanceTransform(free,dist,cv::DIST_L2,cv::DIST_MASK_PRECISE);
  }
  double at(double x,double y) const {
    unsigned i,j;
    if (!map.worldToMap(x,y,i,j)) return 0;
    return res*std::min({double(dist.at<float>(j,i)),i+.5,j+.5,
      dist.cols-i-.5,dist.rows-j-.5});
  }
};
}

void History::event(double t,const char * state,const char * reason) const {
  if (!trace) return;
  static std::ofstream out("/episode/recovery_events.csv",std::ios::app);
  out.precision(12);
  out<<t<<","<<state<<","<<reason<<","<<direction<<","<<t-entered<<std::endl;
}

void History::reset(double t,const char * reason) {
  if (direction) event(t,"EXIT",reason);
  direction=0;
  commands.clear();
  ++epoch;
}
// FollowPath is replaced at every replan. Only the parent goal owns the window.
void History::expire(double t) {
  if (inactive_since && (t < *inactive_since || t-*inactive_since > .25)) {
    reset(t,"FOLLOW_GAP");
    inactive_since.reset();
  }
}

void History::status(const Status & msg, double t, bool navigation) {
  std::lock_guard lock(mutex);
  const action_msgs::msg::GoalStatus * active=nullptr;
  for (const auto & s:msg.status_list) {
    if (s.status!=s.STATUS_EXECUTING) continue;
    if (active) {active=nullptr; break;}  // ambiguous: inhibit scoring immediately
    active=&s;
  }
  if (navigation) {
    if (!active || !navigating || uuid!=active->goal_info.goal_id.uuid)
      reset(t,active?"GOAL_CHANGED":"NAV_INACTIVE");
    navigating=active!=nullptr;
    if (active) uuid=active->goal_info.goal_id.uuid;
    return;
  }
  expire(t);
  if (active) inactive_since.reset();
  else if (executing) inactive_since=t;
  executing=active!=nullptr;
}
void History::observe(double t,bool controller,double v,double w) {
  std::lock_guard lock(mutex);
  expire(t);
  if (!controller || !navigating) {reset(t,controller?"NAV_INACTIVE":"NON_CONTROLLER"); return;}
  if (!executing) return;
  if (!commands.empty() && (t<commands.back().t || t-commands.back().t>.25)) reset(t,"COMMAND_GAP");
  commands.push_back({t,(v!=0 || w!=0) && std::abs(v)<.03 && std::abs(w)<.08});
  while (commands.size()>1 && commands[1].t<=t-2.) commands.pop_front();
}

void ProgressRecoveryCritic::initialize() {
  auto node=parent_.lock();
  clock_=node->get_clock();
  trace_=std::getenv("CH3_TRACE_PROGRESS")!=nullptr;
  history->trace=trace_;
  parameters_handler_->getParamGetter(name_)(weight_,"cost_weight",1.f);
  status_=node->create_subscription<Status>("/follow_path/_action/status",
    rclcpp::QoS(1).reliable().transient_local(),
    [h=history,c=clock_](const Status & s){h->status(s,c->now().seconds());});
  navigation_=node->create_subscription<Status>("/navigate_to_pose/_action/status",
    rclcpp::QoS(1).reliable().transient_local(),
    [h=history,c=clock_](const Status & s){h->status(s,c->now().seconds(),true);});
  cmd_=node->create_subscription<Twist>("/cmd_vel_nav",rclcpp::SensorDataQoS(),
    [h=history,weak=parent_](const Twist & msg,const rclcpp::MessageInfo & info){
      auto n=weak.lock();
      if (!n) return;
      int matches=0;
      bool own=false;
      for (const auto & ep:n->get_publishers_info_by_topic("/cmd_vel_nav")) {
        const auto & gid=ep.endpoint_gid();
        if (std::equal(gid.begin(),gid.end(),info.get_rmw_message_info().publisher_gid.data)) {
          ++matches;
          own=ep.node_name()==n->get_name() && ep.node_namespace()==n->get_namespace();
        }
      }
      h->observe(n->now().seconds(),matches==1 && own,msg.linear.x,msg.angular.z);
    });
}

bool ProgressRecoveryCritic::stalled(Sample p,double gx,double gy) {
  std::lock_guard lock(history->mutex);
  history->expire(p.t);
  const auto & c=history->commands;
  if (epoch_==history->epoch && !poses_.empty()) {
    const auto & last=poses_.back();
    if (std::hypot(gx-gx_,gy-gy_)>.05) history->reset(p.t,"ENDPOINT_CHANGED");
    else if (p.t<last.t || p.t-last.t>.25) history->reset(p.t,"POSE_GAP");
    else if (std::hypot(p.x-last.x,p.y-last.y)>.20) history->reset(p.t,"POSE_JUMP");
  }
  if (!c.empty() && (p.t-c.back().t>.25 || p.t<c.back().t)) history->reset(p.t,"COMMAND_GAP");
  if (poses_.empty() || epoch_!=history->epoch) {
    poses_.clear();
    epoch_=history->epoch; gx_=gx; gy_=gy;
  }
  if (poses_.empty() || p.t>poses_.back().t) poses_.push_back(p);
  while (poses_.size()>1 && poses_[1].t<=p.t-2.) poses_.pop_front();
  auto a=poses_.front();
  if (!history->navigating || !history->executing || c.empty() || p.t-c.back().t>.25 || p.t<c.back().t ||
      p.t-c.front().t<2 || p.t-a.t<2 || std::hypot(p.x-a.x,p.y-a.y)>=.05 ||
      std::abs(wrap(p.yaw-a.yaw))>=5*M_PI/180) return false;
  return 5*std::count_if(c.begin(),c.end(),[](auto & v){return v.dead;})>=4*long(c.size());
}

void ProgressRecoveryCritic::score(CriticData & d) {
  if (!enabled_ || !costmap_ || weight_<=0) return;
  if (d.fail_flag || !d.trajectories.x.shape()[1] || d.model_dt<=0) {
    std::lock_guard lock(history->mutex);
    history->reset(now(),"INVALID_ROLLOUT");
    return;
  }
  const auto & p=d.state.pose.pose;
  const double t=now(), x=p.position.x,y=p.position.y,yaw=tf2::getYaw(p.orientation);
  const double gx=d.goal.position.x,gy=d.goal.position.y;
  const double r=std::hypot(gx-x,gy-y), beta=wrap(std::atan2(gy-y,gx-x)-yaw);
  const bool stuck=stalled({t,x,y,yaw},gx,gy);
  if (trace_) {
    static std::ofstream calls("/episode/cycles.csv",std::ios::app);
    std::lock_guard lock(history->mutex);
    calls.precision(12);
    calls<<t<<","<<r<<","<<beta<<","<<history->executing<<","<<history->commands.size()
         <<","<<history->navigating<<","<<history->epoch<<","<<stuck<<std::endl;
  }
  int preferred=beta>0?1:-1;
  {
    std::lock_guard guard(history->mutex);
    if (epoch_!=history->epoch) return;
    if (history->direction) {
      const char * release=nullptr;
      if (r<=.15) release="GOAL_RADIUS";
      else if (r>.60) release="OUTER_RADIUS";
      else if (std::abs(beta)<=M_PI/9) release="ALIGNED";
      else if (t-history->entered>=12.) release="TIME_LIMIT";
      if (release) {
        history->reset(t,release);
        poses_.clear();
        return;
      }
      if (!history->executing) {
        history->event(t,"HOLD","FOLLOW_PAUSED");
        return;
      }
      preferred=history->direction;
    } else if (!stuck || r<=.15 || r>.50 || std::abs(beta)<M_PI/3) return;
  }
  auto & tr=d.trajectories;
  const size_t steps=tr.x.shape()[1];
  const size_t k=std::min(steps,size_t(std::max(1L,std::lround(.8/d.model_dt))))-1;
  std::unique_lock<Map::mutex_t> lock(*costmap_->getMutex());
  Field field(*costmap_);
  // Frozen padded radius plus cell-centre uncertainty at both ends.
  const double limit=.305+std::sqrt(2.)*field.res;
  std::vector<double> delta(d.costs.size(),-1);
  size_t improving=0;
  double largest=0;
  for (size_t i=0;i<delta.size();++i) {
    size_t j=0;
    for (;j<steps;++j)
      if (field.at(tr.x(i,j),tr.y(i,j))<=limit) break;
    if (j<steps) continue;
    const double turn=wrap(tr.yaws(i,k)-yaw);
    const double residual=std::abs(wrap(std::atan2(gy-tr.y(i,k),gx-tr.x(i,k))-tr.yaws(i,k)));
    double dead=0, rough=0;
    for (j=0;j<=k;++j) {
      dead+=std::abs(d.state.cvx(i,j))<.03 && std::abs(d.state.cwz(i,j))<.08;
      if (j) rough+=sq(d.state.cwz(i,j)-d.state.cwz(i,j-1));
    }
    improving+=preferred*turn>0 && residual<std::abs(beta) && dead<k+1;
    delta[i]=(dead+.1*rough)/(k+1)+residual/M_PI+std::max(0.,-preferred*turn);
    largest=std::max(largest,delta[i]);
  }
  lock.unlock();
  // An action or controller handover during candidate evaluation invalidates the score.
  std::lock_guard guard(history->mutex);
  if (epoch_!=history->epoch || !history->executing) return;
  if (trace_) traceProgress(d,t,delta,improving,weight_,largest);
  if (!improving) {
    const bool safe=std::any_of(delta.begin(),delta.end(),[](double c){return c>=0;});
    if (!safe) history->reset(t,"NO_SAFE");
    else if (history->direction) history->event(t,"HOLD","NO_IMPROVEMENT_ZERO_COST");
    return;
  }
  if (!history->direction) {
    history->direction=preferred;
    history->entered=t;
    history->event(t,"ENTER","STALL_LATERAL");
  } else history->event(t,"HOLD","GEOMETRY_PENDING");
  for (size_t i=0;i<delta.size();++i)
    d.costs(i)+=weight_*(delta[i]<0?largest:delta[i]);
}

void AdaptiveClearanceCritic::initialize() {
  parameters_handler_->getParamGetter(name_)(weight_,"cost_weight",1.f);
  if (std::getenv("CH3_TRACE_PROGRESS")) trace_clock_=parent_.lock()->get_clock();
}

void AdaptiveClearanceCritic::score(CriticData & d) {
  throat_.reset();
  if (!enabled_ || d.fail_flag || !costmap_ || weight_<=0) return;
  auto & path=d.path;
  auto & tr=d.trajectories;
  if (path.x.size()<2 || tr.x.shape()[1]==0) return;
  std::unique_lock<Map::mutex_t> lock(*costmap_->getMutex());
  auto & m=*costmap_;
  const double res=m.getResolution();
  const auto & pos=d.state.pose.pose.position;
  struct Point {double x,y;};
  const size_t n=path.x.size();
  auto distance=[&](size_t i,size_t j) {
    return std::hypot(path.x(i)-path.x(j),path.y(i)-path.y(j));
  };
  // Use a centred metric chord to seed the search, independent of path density.
  size_t nearest=0;
  for (size_t i=1;i<n;++i)
    if (sq(path.x(i)-pos.x)+sq(path.y(i)-pos.y) <
        sq(path.x(nearest)-pos.x)+sq(path.y(nearest)-pos.y)) nearest=i;
  double ahead=std::hypot(path.x(nearest)-pos.x,path.y(nearest)-pos.y);
  for (size_t k=nearest;k<n;++k) {
    if (k>nearest) ahead+=distance(k,k-1);
    if (ahead>1.+1e-6) break;
    size_t lo=k,hi=k;
    while (lo && distance(lo,k)<.30) --lo;
    while (hi+1<n && distance(hi,k)<.30) ++hi;
    if (distance(lo,hi)<res) continue;
    const double heading=std::atan2(path.y(hi)-path.y(lo),path.x(hi)-path.x(lo));
    // Start at the centre of the traversed cell so a sub-cell offset
    // cannot split the two rays across opposite faces of a thin jamb.
    unsigned col,row;
    if (!m.worldToMap(path.x(k),path.y(k),col,row)) continue;
    double px,py;
    m.mapToWorld(col,row,px,py);
    auto hit=[&](double nx,double ny)->std::optional<Point> {
      for (double r=0;r<.86;r+=res/2) {
        unsigned i,j;
        if (!m.worldToMap(px+r*nx,py+r*ny,i,j)) break;
        auto c=m.getCost(i,j);
        if (c==255) break;
        if (c==254) {
          Point b;
          m.mapToWorld(i,j,b.x,b.y);
          return b;
        }
      }
      return {};
    };
    // A thin doorway can be missed by the path normal on a bend. Find
    // opposing jambs, then verify the normal through the path sample.
    for (int step=-8;step<=8;++step) {
      double angle=heading+step*M_PI/36;
      auto left=hit(-std::sin(angle),std::cos(angle));
      if (!left) continue;
      auto right=hit(std::sin(angle),-std::cos(angle));
      if (!right) continue;
      double nx=left->x-right->x,ny=left->y-right->y;
      const double span=std::hypot(nx,ny);
      if (span<=res) continue;
      nx/=span; ny/=span;
      if (ny*std::cos(heading)-nx*std::sin(heading)<std::cos(M_PI/4)) continue;
      auto l=hit(nx,ny),r=hit(-nx,-ny);
      if (!l || !r) continue;
      double ax=l->x-r->x,ay=l->y-r->y;
      if (std::abs(ax*ny-ay*nx)>res/2) continue;
      double w=ax*nx+ay*ny-res*(std::abs(nx)+std::abs(ny));
      if (w<=0 || w>=.85-1e-8 || (throat_ && w>=throat_->width-1e-8)) continue;
      throat_=Section{(l->x+r->x)/2,(l->y+r->y)/2,ny,-nx,w};
    }
  }
  if (trace_clock_) {
    static std::ofstream out("/episode/throat.csv",std::ios::app);
    const auto q=throat_.value_or(Section{});
    out.precision(12);
    out<<trace_clock_->now().seconds()<<","<<pos.x<<","<<pos.y<<","<<q.x<<","<<q.y
       <<","<<q.width<<","<<std::atan2(q.dy,q.dx)<<std::endl;
  }
  if (!throat_) return;
  const auto [x,y,dx,dy,w]=*throat_;
  const double z=std::clamp((.85-w)/.1,0.,1.);
  const double gate=z*z*(3-2*z), angle=std::atan2(dy,dx);
  Field field(m);
  for (size_t i=0;i<d.costs.size();++i) {
    double total=0,margin=0;
    for (size_t j=0;j<tr.x.shape()[1];j+=3) {
      double a=tr.x(i,j)-x,b=tr.y(i,j)-y;
      double along=a*dx+b*dy;
      if (along< -1. || along>.35) continue;
      double factor=along<0 ? 1+along : 1-along/.35;
      double offset=std::abs(b*dx-a*dy);
      double heading=wrap(tr.yaws(i,j)-angle);
      double lateral=.20*std::abs(std::cos(heading))+.23*std::abs(std::sin(heading));
      total+=factor*(sq(std::max(0.,offset-res/2)/(w/2))+1-std::cos(heading));
      double gap=field.at(a+x,b+y)-res/2-lateral;
      margin=std::max(margin,factor*sq(std::max(0.,.08-gap)/.08));
    }
    d.costs(i)+=weight_*gate*(total/((tr.x.shape()[1]+2)/3)+margin);
  }
}
}
PLUGINLIB_EXPORT_CLASS(mppi::critics::ProgressRecoveryCritic,mppi::critics::CriticFunction)
PLUGINLIB_EXPORT_CLASS(mppi::critics::AdaptiveClearanceCritic,mppi::critics::CriticFunction)
