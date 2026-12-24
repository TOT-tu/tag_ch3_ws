#include "capture.hpp"
namespace ch3 {
thread_local Snapshot snapshot;
class ObservedMPPI : public nav2_mppi_controller::MPPIController {
public:
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & speed,
    nav2_core::GoalChecker * checker) override {
    snapshot.begin();
    auto out=MPPIController::computeVelocityCommands(pose,speed,checker);
    snapshot.save(out.twist);
    return out;
  }
};
}
PLUGINLIB_EXPORT_CLASS(ch3::ObservedMPPI,nav2_core::Controller)
