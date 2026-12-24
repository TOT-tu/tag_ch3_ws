#include <nav2_core/controller.hpp>
#include <nav2_mppi_controller/critic_function.hpp>
#include <pluginlib/class_loader.hpp>
#include <iostream>
int main() {
  try {
    pluginlib::ClassLoader<nav2_core::Controller> controllers("nav2_core","nav2_core::Controller");
    auto controller=controllers.createSharedInstance("ch3::ObservedMPPI");
    pluginlib::ClassLoader<mppi::critics::CriticFunction> critics(
      "nav2_mppi_controller","mppi::critics::CriticFunction");
    for (auto x:{"Constraint","Cost","Goal","GoalAngle","PathAlign","PathFollow","PathAngle",
                 "PreferForward","ProgressRecovery","AdaptiveClearance"}) {
      auto c=critics.createSharedInstance(std::string("mppi::critics::")+x+"Critic");
      std::cout<<x<<" PASS"<<std::endl;
    }
  } catch (const std::exception & e) {std::cerr<<e.what()<<std::endl;return 1;}
}
