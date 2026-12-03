#include "nav2_util/node_utils.hpp"
#include <cmath>
#include <memory>
#include <string>
#include <algorithm>
#include <limits>

#include "nav2_core/exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_custom_planner/nav2_custom_planner.hpp"

namespace nav2_custom_planner
{

CustomPlanner::CustomPlanner()
: gen_(rd_())
{
}

CustomPlanner::~CustomPlanner()
{
  clearTree();
}

void CustomPlanner::configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  tf_ = tf;
  node_ = parent.lock();
  name_ = name;
  costmap_ros_ = costmap_ros;
  costmap_ = costmap_ros->getCostmap();
  global_frame_ = costmap_ros->getGlobalFrameID();

  // 参数声明与获取
  nav2_util::declare_parameter_if_not_declared(
      node_, name_ + ".interpolation_resolution", rclcpp::ParameterValue(0.1));
  node_->get_parameter(name_ + ".interpolation_resolution", interpolation_resolution_);

  nav2_util::declare_parameter_if_not_declared(
      node_, name_ + ".step_size", rclcpp::ParameterValue(0.5));
  node_->get_parameter(name_ + ".step_size", step_size_);

  nav2_util::declare_parameter_if_not_declared(
      node_, name_ + ".goal_bias", rclcpp::ParameterValue(0.05));
  node_->get_parameter(name_ + ".goal_bias", goal_bias_);

  nav2_util::declare_parameter_if_not_declared(
      node_, name_ + ".max_iterations", rclcpp::ParameterValue(3000));
  node_->get_parameter(name_ + ".max_iterations", max_iterations_);

  nav2_util::declare_parameter_if_not_declared(
      node_, name_ + ".goal_radius", rclcpp::ParameterValue(0.5));
  node_->get_parameter(name_ + ".goal_radius", goal_radius_);

  // 初始化随机采样范围（使用代价地图边界）
  double origin_x = costmap_->getOriginX();
  double origin_y = costmap_->getOriginY();
  double width = costmap_->getSizeInMetersX();
  double height = costmap_->getSizeInMetersY();
  x_dist_ = std::uniform_real_distribution<>(origin_x, origin_x + width);
  y_dist_ = std::uniform_real_distribution<>(origin_y, origin_y + height);
}

void CustomPlanner::cleanup()
{
  clearTree();
  RCLCPP_INFO(node_->get_logger(), "清理插件 %s", name_.c_str());
}

void CustomPlanner::activate()
{
  RCLCPP_INFO(node_->get_logger(), "激活插件 %s", name_.c_str());
}

void CustomPlanner::deactivate()
{
  RCLCPP_INFO(node_->get_logger(), "停用插件 %s", name_.c_str());
}

void CustomPlanner::clearTree()
{
  for (auto node : tree_)
    delete node;
  tree_.clear();
}

CustomPlanner::Node* CustomPlanner::sample()
{
  // 目标偏置
  if (std::uniform_real_distribution<>(0.0, 1.0)(gen_) < goal_bias_)
  {
    return new Node(goal_x_, goal_y_);
  }
  else
  {
    double x = x_dist_(gen_);
    double y = y_dist_(gen_);
    return new Node(x, y);
  }
}

CustomPlanner::Node* CustomPlanner::nearest(const Node& rand_node)
{
  Node* nearest_node = nullptr;
  double min_dist = std::numeric_limits<double>::max();
  for (auto node : tree_)
  {
    double d = distance(*node, rand_node);
    if (d < min_dist)
    {
      min_dist = d;
      nearest_node = node;
    }
  }
  return nearest_node;
}

CustomPlanner::Node* CustomPlanner::steer(Node* from_node, const Node& to_node)
{
  double dx = to_node.x - from_node->x;
  double dy = to_node.y - from_node->y;
  double dist = std::hypot(dx, dy);
  if (dist < step_size_)
  {
    return new Node(to_node.x, to_node.y, from_node);
  }
  else
  {
    double theta = std::atan2(dy, dx);
    double new_x = from_node->x + step_size_ * std::cos(theta);
    double new_y = from_node->y + step_size_ * std::sin(theta);
    return new Node(new_x, new_y, from_node);
  }
}

bool CustomPlanner::collisionFree(const Node* node)
{
  // 简单碰撞检测：检查代价地图中该点的代价值
  unsigned int mx, my;
  if (costmap_->worldToMap(node->x, node->y, mx, my))
  {
    unsigned char cost = costmap_->getCost(mx, my);
    // 假设 LETHAL_OBSTACLE 表示障碍物
    if (cost >= nav2_costmap_2d::LETHAL_OBSTACLE)
      return false;
  }
  return true;
}

std::vector<CustomPlanner::Node*> CustomPlanner::near(const Node* node)
{
  std::vector<Node*> near_nodes;
  double radius = step_size_ * 2.0;  // 可调参数
  for (auto n : tree_)
  {
    if (distance(*n, *node) < radius)
      near_nodes.push_back(n);
  }
  return near_nodes;
}

double CustomPlanner::distance(const Node& a, const Node& b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

bool CustomPlanner::isGoalReached(const Node* node, const Node* goal)
{
  return distance(*node, *goal) < goal_radius_;
}

nav_msgs::msg::Path CustomPlanner::buildPath(Node* goal_node)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = global_frame_;
  path.header.stamp = node_->now();

  std::vector<Node*> nodes;
  Node* current = goal_node;
  while (current != nullptr)
  {
    nodes.push_back(current);
    current = current->parent;
  }

  // 反转得到从起点到终点的顺序
  std::reverse(nodes.begin(), nodes.end());

  for (auto node : nodes)
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = node->x;
    pose.pose.position.y = node->y;
    pose.pose.orientation.w = 1.0;  // 默认方向
    path.poses.push_back(pose);
  }

  return path;
}

nav_msgs::msg::Path CustomPlanner::createPlan(
    const geometry_msgs::msg::PoseStamped &start,
    const geometry_msgs::msg::PoseStamped &goal)
{
  
  clearTree();

 
  goal_x_ = goal.pose.position.x;
  goal_y_ = goal.pose.position.y;

 
  Node* start_node = new Node(start.pose.position.x, start.pose.position.y, nullptr);
  start_node->cost = 0.0;
  tree_.push_back(start_node);

  Node* goal_node = nullptr;

  
  Node goal_point(goal.pose.position.x, goal.pose.position.y);

  for (int i = 0; i < max_iterations_; ++i)
  {
  
    Node* rand_node = sample();

  
    Node* nearest_node = nearest(*rand_node);

    
    Node* new_node = steer(nearest_node, *rand_node);

    
    if (!collisionFree(new_node))
    {
      delete new_node;
      delete rand_node;
      continue;
    }

    
    auto near_nodes = near(new_node);

    
    Node* best_parent = nearest_node;
    double best_cost = nearest_node->cost + distance(*nearest_node, *new_node);
    for (auto node : near_nodes)
    {
      double candidate_cost = node->cost + distance(*node, *new_node);
      if (candidate_cost < best_cost && collisionFree(steer(node, *new_node)))  
      {
        best_parent = node;
        best_cost = candidate_cost;
      }
    }

    new_node->parent = best_parent;
    new_node->cost = best_cost;

    tree_.push_back(new_node);

   
    for (auto node : near_nodes)
    {
      double potential_cost = new_node->cost + distance(*new_node, *node);
      if (potential_cost < node->cost && collisionFree(steer(new_node, *node)))
      {
        node->parent = new_node;
        node->cost = potential_cost;
      }
    }

    delete rand_node;  

    
    if (isGoalReached(new_node, &goal_point))
    {
      goal_node = new_node;
      break;
    }
  }

  if (goal_node == nullptr)
  {
    throw nav2_core::PlannerException("RRT* 未能找到可行路径");
  }

  
  nav_msgs::msg::Path path = buildPath(goal_node);

 
 

  return path;
}

}  // namespace nav2_custom_planner

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(nav2_custom_planner::CustomPlanner, nav2_core::GlobalPlanner)