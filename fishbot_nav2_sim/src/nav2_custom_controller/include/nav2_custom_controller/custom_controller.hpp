#ifndef NAV2_CUSTOM_CONTROLLER__NAV2_CUSTOM_CONTROLLER_HPP_
#define NAV2_CUSTOM_CONTROLLER__NAV2_CUSTOM_CONTROLLER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "nav2_core/controller.hpp"
#include "rclcpp/rclcpp.hpp"
#include "nav2_util/robot_utils.hpp"
#include "nav_msgs/msg/path.hpp"               // 用于 global_plan_
#include "geometry_msgs/msg/twist_stamped.hpp" // 用于 cmd_vel 返回值

namespace nav2_custom_controller {

class CustomController : public nav2_core::Controller {
public:
  CustomController() = default;
  ~CustomController() override = default;

  void configure(
      const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent,
      std::string name,
      std::shared_ptr<tf2_ros::Buffer> tf,
      std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
      const geometry_msgs::msg::PoseStamped &pose,
      const geometry_msgs::msg::Twist &velocity,
      nav2_core::GoalChecker *goal_checker) override;

  void setPlan(const nav_msgs::msg::Path &path) override;
  void setSpeedLimit(const double &speed_limit, const bool &percentage) override;

protected:
  // 辅助方法
  geometry_msgs::msg::PoseStamped getNearestTargetPose(
      const geometry_msgs::msg::PoseStamped &current_pose);

  double calculateAngleDifference(
      const geometry_msgs::msg::PoseStamped &current_pose,
      const geometry_msgs::msg::PoseStamped &target_pose);

private:
  // 插件名称
  std::string plugin_name_;

  // ROS 相关指针
  nav2_util::LifecycleNode::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D *costmap_;  // 暂未使用，保留以备后续扩展

  // 全局路径
  nav_msgs::msg::Path global_plan_;

  // PID 参数
  double kp_linear_{0.4};   // 默认值
  double kp_angular_{1.0};
  double ki_{0.01};
  double kd_{0.08};

  // PID 状态变量
  double integral_{0.0};
  double last_error_{0.0};

  // 运动限制参数
  double max_linear_speed_{0.15};
  double max_angular_speed_{0.4};
  double control_frequency_{10.0};
  double robot_radius_{0.1};
};

} // namespace nav2_custom_controller

#endif // NAV2_CUSTOM_CONTROLLER__NAV2_CUSTOM_CONTROLLER_HPP_