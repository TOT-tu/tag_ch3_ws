#include "critics.hpp"
#include <cassert>
#include <iostream>
#include <pluginlib/class_loader.hpp>
#ifdef NDEBUG
#error Assertions must be active
#endif

using namespace mppi;
using namespace mppi::critics;
using Map=nav2_costmap_2d::Costmap2D;

struct Recovery : ProgressRecoveryCritic {
  double time=0;
  double now() const override {return time;}
  Recovery(Map & m) {
    costmap_=&m;
    enabled_=true;
    Status s;
    s.status_list.resize(1);
    s.status_list[0].status=2;
    history->status(s,time,true);
    history->status(s,time);
  }
  void update(int id,bool nav=false) {
    Status s;
    if (id>=0) {
      s.status_list.resize(1);
      s.status_list[0].status=2;
      s.status_list[0].goal_info.goal_id.uuid[0]=id;
    }
    history->status(s,time,nav);
  }
  int active() const {return history->direction;}
  double since() const {return history->entered;}
  size_t deadCount() const {return std::count_if(history->commands.begin(),history->commands.end(),[](auto c){return c.dead;});}
  bool empty() const {return history->commands.empty();
  }
  void tick(CriticData & d,double v=.01,bool own=true) {
    time+=.08;
    history->observe(time,own,v,0);
    score(d);
  }
};
struct Space : AdaptiveClearanceCritic {
  const auto & selected() const {return throat_;}
  Space(Map & m) {costmap_=&m; enabled_=true;}
};
int main() {
  pluginlib::ClassLoader<CriticFunction> loader("nav2_mppi_controller",
    "mppi::critics::CriticFunction");
  for (auto name:{"ProgressRecoveryCritic","AdaptiveClearanceCritic"}) {
    auto plugin=loader.createSharedInstance(std::string("mppi::critics::")+name);
    assert(plugin);
  }
  constexpr size_t n=700, steps=30;
  Map map(120,120,.05,-3.,-3.,0);
  Recovery recovery(map);
  Space space(map);
  models::State state;
  models::Trajectories tr;
  models::Path path;
  state.reset(n,steps);
  tr.reset(n,steps);
  path.reset(21);
  for (int i=0;i<=20;++i) path.x(i)=.05*i;
  state.pose.pose.orientation.w=1.;
  geometry_msgs::msg::Pose goal;
  goal.position.x=-.2;
  goal.position.y=.2;
  xt::xtensor<float,1> costs=xt::zeros<float>({n});
  float dt=.08;
  CriticData d{state,tr,path,goal,costs,dt,false,nullptr,nullptr,std::nullopt,std::nullopt};
  for (size_t i=0;i<n;++i) {
    for (size_t j=0;j<steps;++j) {
      state.cwz(i,j)=(i%2?-1:1)*(.3+.001*(i/2));
      tr.yaws(i,j)=state.cwz(i,j)*dt*(j+1);
    }
  }
  auto zero=[&]{for (auto c:costs) assert(c==0);};
  {
    Recovery h(map);
    auto & pose=state.pose.pose;
    auto orient=[&](double degrees) {
      double angle=degrees*M_PI/180;
      pose.orientation.z=std::sin(angle/2);
      pose.orientation.w=std::cos(angle/2);
      for(size_t i=0;i<n;++i) for(size_t j=0;j<steps;++j)
        tr.yaws(i,j)=angle+state.cwz(i,j)*dt*(j+1);
    };
    auto enter=[&] {
      orient(0);
      pose.position.x=pose.position.y=0;
      for(int i=0;i<31;++i) {costs.fill(0); h.tick(d);}
      assert(h.active()==1 && costs(0)<costs(1));
    };
    auto release=[&] {
      costs.fill(0); h.score(d); zero();
      assert(!h.active() && h.empty());
      h.tick(d); zero();
    };
    enter();
    for(int i=1;i<=30;++i) {
      orient(i*3.);
      costs.fill(0); h.tick(d,.12);
      assert(h.active()==1 && costs(1)>costs(0));
    }
    assert(h.deadCount()==0);
    orient(116); release(); // beta = 19 degrees
    enter();
    pose.position.x=-.1; pose.position.y=.1;
    release();
    enter();
    pose.position.x=.15; h.tick(d);
    h.tick(d); pose.position.x=.30; h.tick(d);
    assert(h.active()==1); // r=0.539
    pose.position.x=.40; release();
    enter();
    const double begin=h.since();
    while(h.time+.08<begin+12.) {h.tick(d,.12);assert(h.active()==1);}
    h.time=begin+12.; release();
    enter(); map.setCost(60,60,254); release(); map.setCost(60,60,0);
    enter(); h.update(11,true); release();
    enter(); costs.fill(0); h.tick(d,0,false); zero(); release();
    enter(); orient(-50); h.tick(d); assert(h.active()==1); // cross +/-pi
    h.time+=.26; release();
    orient(0);
    std::cout<<"latched direction, deadband, geometry, timeout, safety and takeover PASS"<<std::endl;
  }
  {
    Recovery test(map);
    for (int i=0;i<=26;++i) {
      if (i==12 || i==24) test.update(-1);
      if (i==13 || i==25) test.update(i);
      costs.fill(0);
      test.tick(d);
      if (i<25) zero();
    }
    assert(costs(0)<costs(1));
    auto inhibited=[&] {costs.fill(0); test.score(d); zero();};
    auto accumulate=[&] {
      for (int i=0;i<31;++i) {costs.fill(0); test.tick(d);}
      assert(costs(0)<costs(1));
    };
    test.update(-1);
    inhibited();
    test.time+=.1;
    test.update(42);
    test.tick(d);
    assert(costs(0)<costs(1));
    test.update(43);
    costs.fill(0); test.tick(d);
    assert(costs(0)<costs(1));
    goal.position.x-=.06;
    inhibited(); assert(test.empty());
    goal.position.x+=.06;
    accumulate();
    test.update(2,true);
    inhibited(); assert(test.empty());
    accumulate();
    costs.fill(0); test.tick(d,0,false);
    zero(); assert(test.empty());
    accumulate();
    test.update(-1);
    test.time+=.26;
    test.update(44);
    assert(test.empty()); inhibited();
    accumulate();
    state.pose.pose.position.x=.21;
    inhibited(); assert(test.empty());
    state.pose.pose.position.x=0;
    accumulate();
    test.time+=.26;
    inhibited(); assert(test.empty());
    std::cout<<"replan continuity, gaps, parent, endpoint, takeover, pose and stream PASS"<<std::endl;
  }
  for (int i=0;i<35;++i) recovery.tick(d,.3);
  zero();
  auto warm=[&] {
    for (int i=0;i<30;++i) {costs.fill(0); recovery.tick(d);}
  };
  warm();
  auto left=costs;
  assert(left(0)<left(1));
  goal.position.y=-.2;
  warm();
  for (size_t i=0;i<n;++i) assert(left(i)==costs(i^1));
  costs.fill(0);
  recovery.tick(d,0,false);
  zero();
  for (int i=0;i<24;++i) recovery.tick(d);
  zero();
  for (auto x:{-.15,-.51,.35}) {
    goal.position.x=x; goal.position.y=0;
    warm(); zero();
  }
  // A commanded crawl alone must not trigger if measured progress is adequate.
  goal.position.x=-.2;
  goal.position.y=.2;
  for (int i=0;i<32;++i) {
    state.pose.pose.position.x=.003*i;
    recovery.tick(d);
    zero();
  }
  state.pose.pose.position.x=0;
  goal.position.y=0;
  goal.position.x=-.50;
  warm();
  assert(costs(0)<costs(1));
  map.setCost(60,60,254);
  costs.fill(17);
  recovery.score(d);
  for (auto c:costs) assert(c==17);
  map.setCost(60,60,0);
  assert(!recovery.active() && recovery.empty()); warm();
  tr.x(0,29)=4;
  costs.fill(0);
  recovery.score(d);
  assert(costs(0)>=costs(1) && costs(1)>0);
  tr.x(0,29)=0;
  std::cout<<"pluginlib, progress gates, mirror, blocked and mixed paths PASS"<<std::endl;

  auto door=[&](int cells,bool both=true) {
    std::fill_n(map.getCharMap(),14400,0);
    int low=60-cells/2;
    for (unsigned j=0;j<120;++j)
      if (j<unsigned(low) || (both && j>=unsigned(low+cells))) map.setCost(75,j,254);
  };
  for (size_t j=0;j<steps;++j) {
    tr.x(0,j)=tr.x(1,j)=tr.x(2,j)=.7;
    tr.y(1,j)=.1;
    tr.yaws(0,j)=tr.yaws(1,j)=0;
    tr.yaws(2,j)=.5;
  }
  auto assess=[&]{costs.fill(0); space.score(d);};
  assess(); zero();
  door(14,false); assess(); zero();
  door(17); assess(); zero();
  door(14);
  map.setCost(75,67,255); // unknown on one side cannot certify a doorway
  assess(); zero();
  door(16); assess();
  double fade=costs(1);
  door(15); assess();
  assert(fade>0 && fade<costs(1));
  door(14); assess();
  assert(costs(0)==0 && costs(1)>0 && costs(2)>0);
  door(10); assess();
  assert(costs(0)>0);
  std::cout<<"width, fade, margin and heading PASS"<<std::endl;
  // The first 80 cm opening is followed by a 70 cm throat. A forward
  // 20 cm path chord at the throat points diagonally across the jamb.
  door(14);
  for (unsigned j=0;j<120;++j)
    if (j<52 || j>=68) map.setCost(66,j,254);
  for (int i=15;i<=20;++i) path.y(i)=(i-15)*.03;
  assess();
  assert(space.selected());
  auto q=*space.selected();
  std::cout<<"throat x="<<q.x<<" width="<<q.width<<" dy="<<q.dy<<std::endl;
  assert(std::abs(q.x-.775)<1e-6 && std::abs(q.width-.70)<1e-6);
  assert(std::abs(q.dy)<1e-6 && q.dx>.999 && costs(0)<costs(1));
  for (int i=15;i<=20;++i) path.y(i)=-path.y(i);
  assess();
  assert(space.selected() && std::abs(space.selected()->dy)<1e-6);
  for (int i=15;i<=20;++i) path.y(i)=0;
  for (unsigned j=0;j<120;++j) map.setCost(75,j,0);
  assess();
  assert(space.selected() && std::abs(space.selected()->width-.8)<1e-6);
  std::cout<<"oblique path, minimum section and stable normal PASS"<<std::endl;
  door(14);
  goal.position.x=-.2; goal.position.y=.2;
  warm();
  // Include forward, curved, and stationary samples. Preserve pure rotation alternatives.
  for (size_t i=4;i<n;++i) {
    double x=0,y=0;
    for (size_t j=0;j<steps;++j) {
      double v=.025*(i%25);
      state.cvx(i,j)=v;
      tr.x(i,j)=x+=v*dt*std::cos(tr.yaws(i,j));
      tr.y(i,j)=y+=v*dt*std::sin(tr.yaws(i,j));
    }
  }
  std::vector<double> times;
  for (int k=0;k<220;++k) {
    costs.fill(0);
    auto start=std::chrono::steady_clock::now();
    recovery.score(d);
    float a=costs(1);
    space.score(d);
    double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    assert(a>0 && costs(1)>a);
    for (float c:costs) assert(std::isfinite(c));
    if (k>=20) times.push_back(ms);
  }
  std::sort(times.begin(),times.end());
  std::cout<<"700x30 ms median="<<times[99]<<" P95="<<times[189]<<" max="<<times.back()<<std::endl;
  assert(times[189]<5.);
}
