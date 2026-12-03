#ifndef NAV2_CUSTOM_PLANNER__NAV2_CUSTOM_PLANNER_HPP_
#define NAV2_CUSTOM_PLANNER__NAV2_CUSTOM_PLANNER_HPP_

#include <memory>
#include <string>
#include <random>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "nav2_util/robot_utils.hpp"
#include "nav_msgs/msg/path.hpp"

namespace nav2_custom_planner {

class CustomPlanner : public nav2_core::GlobalPlanner {
public:
  CustomPlanner();
  ~CustomPlanner();

  void configure(
      const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent, std::string name,
      std::shared_ptr<tf2_ros::Buffer> tf,
      std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  nav_msgs::msg::Path
  createPlan(const geometry_msgs::msg::PoseStamped &start,
             const geometry_msgs::msg::PoseStamped &goal) override;

private:
  struct Node {
    double x, y;
    double cost;
    Node* parent;
    Node(double x_, double y_, Node* parent_ = nullptr)
        : x(x_), y(y_), cost(0.0), parent(parent_) {}
  };

  void clearTree();
  Node* sample();
  Node* nearest(const Node& rand_node);
  Node* steer(Node* from_node, const Node& to_node);
  bool collisionFree(const Node* node);               // 点碰撞检测（保留备用）
  bool isSegmentCollisionFree(const Node* from, const Node* to);  // 线段碰撞检测
  std::vector<Node*> near(const Node* node);
  double distance(const Node& a, const Node& b);
  bool isGoalReached(const Node* node, const Node* goal);
  nav_msgs::msg::Path buildPath(Node* goal_node);

  std::shared_ptr<tf2_ros::Buffer> tf_;
  nav2_util::LifecycleNode::SharedPtr node_;
  std::string name_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D* costmap_;
  std::string global_frame_;

  std::random_device rd_;
  std::mt19937 gen_;
  std::uniform_real_distribution<double> x_dist_;
  std::uniform_real_distribution<double> y_dist_;

  double interpolation_resolution_;
  double step_size_;
  double goal_bias_;
  int max_iterations_;
  double goal_radius_;

  std::vector<Node*> tree_;
  double goal_x_;
  double goal_y_;
};

}  // namespace nav2_custom_planner

#endif  // NAV2_CUSTOM_PLANNER__NAV2_CUSTOM_PLANNER_HPP_