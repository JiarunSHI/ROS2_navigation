// custom_controller.cpp
#include "nav2_custom_controller/custom_controller.hpp"
#include "nav2_core/exceptions.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "nav2_util/node_utils.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

namespace nav2_custom_controller
{

void CustomController::configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
    node_ = parent.lock();
    costmap_ros_ = costmap_ros;
    tf_ = tf;
    plugin_name_ = name;

    // 声明并获取PID参数
    nav2_util::declare_parameter_if_not_declared(
        node_, plugin_name_ + ".kp_linear", rclcpp::ParameterValue(0.4));
    node_->get_parameter(plugin_name_ + ".kp_linear", kp_linear_);

    nav2_util::declare_parameter_if_not_declared(
        node_, plugin_name_ + ".kp_angular", rclcpp::ParameterValue(1.0));
    node_->get_parameter(plugin_name_ + ".kp_angular", kp_angular_);

    nav2_util::declare_parameter_if_not_declared(
        node_, plugin_name_ + ".ki", rclcpp::ParameterValue(0.01));
    node_->get_parameter(plugin_name_ + ".ki", ki_);

    nav2_util::declare_parameter_if_not_declared(
        node_, plugin_name_ + ".kd", rclcpp::ParameterValue(0.08));
    node_->get_parameter(plugin_name_ + ".kd", kd_);

    nav2_util::declare_parameter_if_not_declared(
        node_, plugin_name_ + ".max_linear_speed", rclcpp::ParameterValue(0.15));
    node_->get_parameter(plugin_name_ + ".max_linear_speed", max_linear_speed_);

    nav2_util::declare_parameter_if_not_declared(
        node_, plugin_name_ + ".max_angular_speed", rclcpp::ParameterValue(0.4));
    node_->get_parameter(plugin_name_ + ".max_angular_speed", max_angular_speed_);

    nav2_util::declare_parameter_if_not_declared(
        node_, plugin_name_ + ".control_frequency", rclcpp::ParameterValue(10.0));
    node_->get_parameter(plugin_name_ + ".control_frequency", control_frequency_);

    nav2_util::declare_parameter_if_not_declared(
        node_, plugin_name_ + ".robot_radius", rclcpp::ParameterValue(0.1));
    node_->get_parameter(plugin_name_ + ".robot_radius", robot_radius_);

    // 初始化PID状态
    integral_ = 0.0;
    last_error_ = 0.0;
}

void CustomController::cleanup()
{
    RCLCPP_INFO(node_->get_logger(),
                "清理控制器：%s 类型为 nav2_custom_controller::CustomController",
                plugin_name_.c_str());
}

void CustomController::activate()
{
    RCLCPP_INFO(node_->get_logger(),
                "激活控制器：%s 类型为 nav2_custom_controller::CustomController",
                plugin_name_.c_str());
}

void CustomController::deactivate()
{
    RCLCPP_INFO(node_->get_logger(),
                "停用控制器：%s 类型为 nav2_custom_controller::CustomController",
                plugin_name_.c_str());
}

geometry_msgs::msg::TwistStamped CustomController::computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped &pose,
    const geometry_msgs::msg::Twist & /*velocity*/,
    nav2_core::GoalChecker * /*goal_checker*/)
{
    // 1. 检查路径是否为空
    if (global_plan_.poses.empty())
    {
        throw nav2_core::PlannerException("收到长度为零的路径");
    }

    // 2. 将机器人当前姿态转换到全局计划坐标系中
    geometry_msgs::msg::PoseStamped pose_in_globalframe;
    if (!nav2_util::transformPoseInTargetFrame(
            pose, pose_in_globalframe, *tf_, global_plan_.header.frame_id, 0.1))
    {
        throw nav2_core::PlannerException("无法将机器人姿态转换为全局计划的坐标系");
    }

    // 3. 获取最近的目标点（下一个要跟踪的点）
    auto target_pose = getNearestTargetPose(pose_in_globalframe);

    // 4. 计算距离误差和角度误差
    double dx = target_pose.pose.position.x - pose_in_globalframe.pose.position.x;
    double dy = target_pose.pose.position.y - pose_in_globalframe.pose.position.y;
    double distance_error = std::hypot(dx, dy);

    // 到达判断
    if (distance_error < robot_radius_)
    {
       
        geometry_msgs::msg::TwistStamped cmd_vel;
        cmd_vel.header.frame_id = pose_in_globalframe.header.frame_id;
        cmd_vel.header.stamp = node_->get_clock()->now();
        cmd_vel.twist.linear.x = 0.0;
        cmd_vel.twist.angular.z = 0.0;
        RCLCPP_INFO(node_->get_logger(), "✅ 到达目标点！距离误差 = %.3f m", distance_error);
        return cmd_vel;
    }

    
    double current_yaw = tf2::getYaw(pose_in_globalframe.pose.orientation);
    double desired_yaw = std::atan2(dy, dx);
    double angle_error = desired_yaw - current_yaw;
   
    angle_error = std::atan2(std::sin(angle_error), std::cos(angle_error));

   
    double dt = 1.0 / control_frequency_;  
    integral_ += angle_error * dt;
    double derivative = (angle_error - last_error_) / dt;
    double angular_vel = kp_angular_ * angle_error + ki_ * integral_ + kd_ * derivative;
    last_error_ = angle_error;

    
    angular_vel = std::clamp(angular_vel, -max_angular_speed_, max_angular_speed_);

   
    double linear_vel = kp_linear_ * distance_error;
    linear_vel = std::min(linear_vel, max_linear_speed_);

    
    if (std::abs(angle_error) > 0.5) 
    {
        linear_vel *= 0.5;
    }

    // 7. 构建速度命令
    geometry_msgs::msg::TwistStamped cmd_vel;
    cmd_vel.header.frame_id = pose_in_globalframe.header.frame_id;
    cmd_vel.header.stamp = node_->get_clock()->now();
    cmd_vel.twist.linear.x = linear_vel;
    cmd_vel.twist.angular.z = angular_vel;

    RCLCPP_INFO(node_->get_logger(),
                "控制器：%s 发送速度 (%.3f m/s, %.3f rad/s) | 距离误差=%.3f m 角度误差=%.3f rad",
                plugin_name_.c_str(), linear_vel, angular_vel, distance_error, angle_error);

    return cmd_vel;
}

void CustomController::setSpeedLimit(const double &speed_limit, const bool &percentage)
{
    // 可根据需要实现速度限制
    (void)percentage;
    (void)speed_limit;
}

void CustomController::setPlan(const nav_msgs::msg::Path &path)
{
    global_plan_ = path;
    // 重置PID状态（可选）
    integral_ = 0.0;
    last_error_ = 0.0;
}

geometry_msgs::msg::PoseStamped CustomController::getNearestTargetPose(
    const geometry_msgs::msg::PoseStamped &current_pose)
{
    // 此函数保持原样：找到最近点，删除已过路径，返回下一个目标点
    using nav2_util::geometry_utils::euclidean_distance;
    int nearest_pose_index = 0;
    double min_dist = euclidean_distance(current_pose, global_plan_.poses.at(0));
    for (size_t i = 1; i < global_plan_.poses.size(); ++i)
    {
        double dist = euclidean_distance(current_pose, global_plan_.poses.at(i));
        if (dist < min_dist)
        {
            nearest_pose_index = i;
            min_dist = dist;
        }
    }

    // 擦除已走过的路径（保留从最近点开始的部分）
    global_plan_.poses.erase(global_plan_.poses.begin(),
                             global_plan_.poses.begin() + nearest_pose_index);

    // 如果只剩下一个点，则返回该点；否则返回下一个点（即索引1）
    if (global_plan_.poses.size() == 1)
    {
        return global_plan_.poses.at(0);
    }
    return global_plan_.poses.at(1);
}

double CustomController::calculateAngleDifference(
    const geometry_msgs::msg::PoseStamped &current_pose,
    const geometry_msgs::msg::PoseStamped &target_pose)
{
    // 此函数可保留，但在新代码中我们直接在computeVelocityCommands中计算角度差
    // 为保持完整性，此处提供实现
    double current_yaw = tf2::getYaw(current_pose.pose.orientation);
    double target_angle = std::atan2(
        target_pose.pose.position.y - current_pose.pose.position.y,
        target_pose.pose.position.x - current_pose.pose.position.x);
    double angle_diff = target_angle - current_yaw;
    // 归一化
    angle_diff = std::atan2(std::sin(angle_diff), std::cos(angle_diff));
    return angle_diff;
}

} // namespace nav2_custom_controller

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(nav2_custom_controller::CustomController, nav2_core::Controller)