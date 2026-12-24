#pragma once
#include <deque>
#include <mutex>
#include <action_msgs/msg/goal_status_array.hpp>
#include <nav2_mppi_controller/critic_function.hpp>

namespace mppi::critics {
using Status = action_msgs::msg::GoalStatusArray;
using Twist = geometry_msgs::msg::Twist;

struct History {
  struct Command { double t; bool dead; };
  std::mutex mutex;
  std::deque<Command> commands;
  std::array<uint8_t,16> uuid{};
  bool navigating = false, executing = false;
  std::optional<double> inactive_since;
  void expire(double t);
  unsigned epoch = 0;
  // Guarded by mutex, including asynchronous goal and command callbacks.
  int direction = 0;
  double entered = 0;
  bool trace = false;
  void event(double t, const char * state, const char * reason) const;
  void reset(double t, const char * reason);
  void status(const Status & msg, double t, bool navigation=false);
  void observe(double t, bool controller, double v, double w);
};

class ProgressRecoveryCritic : public CriticFunction {
public:
  void initialize() override;
  void score(CriticData &) override;
protected:
  std::shared_ptr<History> history = std::make_shared<History>();
  virtual double now() const {return clock_->now().seconds();}
private:
  bool trace_=false;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Subscription<Twist>::SharedPtr cmd_;
  rclcpp::Subscription<Status>::SharedPtr status_, navigation_;
  struct Sample { double t,x,y,yaw; };
  std::deque<Sample> poses_;
  unsigned epoch_ = 0;
  double gx_=0, gy_=0;
  float weight_=1;
  bool stalled(Sample p, double gx, double gy);
};

class AdaptiveClearanceCritic : public CriticFunction {
public:
  void initialize() override;
  void score(CriticData &) override;
protected:
  struct Section { double x,y,dx,dy,width; };
  std::optional<Section> throat_;
private:
  float weight_=1;
  rclcpp::Clock::SharedPtr trace_clock_;
};
}
