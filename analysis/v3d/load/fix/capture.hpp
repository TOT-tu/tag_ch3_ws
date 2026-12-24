#pragma once
#include <nav2_mppi_controller/controller.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <fstream>

namespace ch3 {
// Only valid during one native computeVelocityCommands invocation, one iteration.
struct Snapshot {
  const xt::xtensor<float,1> * total=nullptr;
  std::array<float,700*18> rows{};
  double t=0;
  void begin() { total=nullptr; }
  void save(const geometry_msgs::msg::Twist & cmd) {
    if (!total) return;
    for (size_t i=0;i<700;++i) rows[18*i+5]=(*total)(i);
    static std::ofstream stream("/episode/candidates.bin",std::ios::binary|std::ios::app);
    const double header[]={t,cmd.linear.x,cmd.angular.z};
    stream.write(reinterpret_cast<const char*>(header),sizeof(header));
    stream.write(reinterpret_cast<const char*>(rows.data()),sizeof(rows)).flush();
    total=nullptr;
  }
};
extern thread_local Snapshot snapshot;
}
