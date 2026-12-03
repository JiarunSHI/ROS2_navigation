# FishBot Nav2 仿真：自定义全局规划与路径跟踪

这是一个独立的 ROS 2 Humble / Gazebo Classic 导航学习与实验工程。机器人在已知二维地图中通过 AMCL 定位，由自定义全局规划器生成路径，再由自定义路径跟踪控制器输出差速运动指令。

本目录用于加入 [JiarunSHI/ROS2_navigation](https://github.com/JiarunSHI/ROS2_navigation)，作为与该仓库真实小车工程分开的仿真实验。它拥有自己的 `src/`、编译目录和启动步骤，使用 RViz 手动设置初始位姿与目标，无需巡检、语音或拍照服务。

## 参考来源与项目定制

基础工程和学习参考来自鱼香 ROS（FishROS / 小鱼）的公开示例：

- [fishros/ros2_patrol_robot](https://github.com/fishros/ros2_patrol_robot)：FishBot 机器人描述、导航配置与应用工程参考。本目录仅整理基础导航部分。
- [fishros/ros2bookcode](https://github.com/fishros/ros2bookcode)：《ROS 2 机器人开发：从入门到实践》配套代码，提供建模仿真、导航及 Nav2 插件开发的学习参考。
- [Navigation2](https://github.com/ros-navigation/navigation2) 与 [Nav2 文档](https://docs.nav2.org/)：AMCL、代价地图、行为树、规划/控制服务器等导航框架。
- [ros2_control](https://github.com/ros-controls/ros2_control) 与 [ros2_controllers](https://github.com/ros-controls/ros2_controllers)：底盘关节控制和差速驱动接口。

本项目定制的重点是 `nav2_custom_planner` 与 `nav2_custom_controller` 的算法实现和 Nav2 集成：在标准插件接口上探索 RRT* 式采样规划，以及距离比例控制与角度 PID 相结合的路径跟踪，并通过速度限幅与大转角降速约束运动指令。RRT*、PID 和 Nav2 框架均为已有方法；这里的“自定义”指具体实现、参数和集成方式。

原文件中的维护者、许可证和版权信息予以保留。来源范围、模块分工和本次整理内容见 [SOURCES.md](SOURCES.md)。

## 完整导航需要提交哪些包

| 包 | 在导航流程中的作用 | 主要入口 |
| --- | --- | --- |
| `fishbot_description` | 差速底盘模型、Gazebo 场景、激光雷达、ros2_control 和里程计 | `launch/gazebo_sim.launch.py` |
| `fishbot_navigation2` | 加载 `room` 地图，配置 AMCL、代价地图、规划/控制插件并启动 RViz | `launch/navigation2.launch.py` |
| `nav2_custom_planner` | 实现 `nav2_core::GlobalPlanner`，输出全局路径 | `src/nav2_custom_planner.cpp` |
| `nav2_custom_controller` | 实现 `nav2_core::Controller`，将路径转换为运动指令 | `src/custom_controller.cpp` |

这四个包及其地图、场景、URDF/Xacro、配置、插件 XML、头文件和构建文件都应提交。它们共同构成仿真导航所需的本地代码，ROS 2 / Nav2 / Gazebo 等系统依赖通过包管理器安装。

本目录不包含 `autopatrol_robot`、`autopatrol_interfaces`、`fishbot_application`、`fishbot_application_cpp` 或独立的 `pluginlib/motion_control_system` 演示。机器人描述包中未使用的初始建模示例、机械臂示例和旧底盘插件示例也未收录。

模型中保留了相机与 IMU 的描述，因为当前 Xacro 引用了它们；基础导航采用激光和里程计，没有接入视觉导航或 IMU 融合定位。

## 数据流与坐标系

```mermaid
flowchart TD
    A["RViz：目标位姿"] --> B["Nav2 行为树"]
    B --> C["自定义全局规划器"]
    B --> D["自定义路径跟踪控制器"]
    E["已有地图、AMCL 与代价地图"] --> C
    E -->|"当前位姿"| D
    C -->|"Path"| D
    D --> F["速度平滑与差速底盘"]
    F -->|"激光与里程计反馈"| E
```

- `/scan`：Gazebo 激光雷达数据，用于 AMCL 和障碍物地图更新。
- `/odom`：差速控制器输出的里程计。
- `map → odom`：AMCL 提供的定位修正。
- `odom → base_footprint`：差速控制器提供的里程计变换。
- `base_footprint → base_link → sensor links`：机器人模型和 `robot_state_publisher` 提供的变换。
- 控制器输出经 Nav2 速度平滑器发布到 `/cmd_vel`，再映射到差速控制器的 `cmd_vel_unstamped` 输入。

当前流程加载已有地图，不包含 SLAM 建图步骤。

## 自定义全局规划的思想

实现位于 [nav2_custom_planner.cpp](src/nav2_custom_planner/src/nav2_custom_planner.cpp)。

`CustomPlanner` 按 Nav2 插件生命周期接收全局代价地图，使用采样树搜索起点到目标附近的路线：

1. 以机器人当前位置作为根节点。
2. 在地图边界内随机采样，并以一定概率直接采样目标位置。
3. 查找最近树节点，按给定步长向采样点扩展。
4. 在新节点邻域中比较累计路径长度，选择代价更低的父节点。
5. 尝试通过新节点重连邻域节点，降低已有路径的长度。
6. 到达目标邻域后回溯父节点，输出 `nav_msgs/Path`。

这份实现采用 RRT* 的选父与重连思路，并在找到首条满足目标邻域条件的路径后返回。优化代价是累计欧氏路径长度，当前没有把膨胀区代价、转弯平滑性或差速运动学约束加入目标函数。

| 参数 | 当前值 | 来源 |
| --- | --- | --- |
| `step_size` | `0.5 m` | 插件默认值 |
| `goal_bias` | `0.05` | 插件默认值 |
| `max_iterations` | `3000` | 插件默认值 |
| `goal_radius` | `0.5 m` | 插件默认值 |
| `interpolation_resolution` | `0.1 m` | YAML 配置；当前尚未用于路径插值 |

该实现仍存在连接线段碰撞检测、终点补齐等限制，见下文“当前实现边界”。

## 自定义路径跟踪的思想

实现位于 [custom_controller.cpp](src/nav2_custom_controller/src/custom_controller.cpp)。

`CustomController` 接收全局路径，将机器人位姿变换到路径坐标系，找到最近路径点并裁掉已经经过的部分，选择其后一个路径点作为跟踪目标。

以机器人当前位置到跟踪点的距离作为 `distance_error`，以朝向跟踪点所需的航向差作为 `angle_error`，并将角度误差归一化至 `[-π, π]`：

```text
linear_velocity  = min(kp_linear * distance_error, max_linear_speed)
angular_velocity = clamp(kp_angular * angle_error
                         + ki * integral(angle_error)
                         + kd * derivative(angle_error),
                         -max_angular_speed, max_angular_speed)
```

当 `|angle_error| > 0.5 rad` 时，线速度减半；当距离当前跟踪点小于停止阈值时，输出零速度。整体思路是用距离比例控制调节前进速度，用角度 PID 调节转向。

| 参数 | 当前值 | 含义 |
| --- | --- | --- |
| `kp_linear` | `0.4` | 距离比例增益，插件默认值 |
| `kp_angular` / `ki` / `kd` | `1.0 / 0.01 / 0.08` | 角度 PID 增益，插件默认值 |
| `max_linear_speed` | `0.1 m/s` | YAML 配置的最大前进速度 |
| `max_angular_speed` | `1.0 rad/s` | YAML 配置的最大角速度绝对值 |
| `robot_radius` | `0.1 m` | 插件中用于跟踪点的停止阈值；并非代价地图的机器人半径 |

该控制器当前没有使用局部代价地图评估候选速度或预测轨迹碰撞，不能据此声称已实现完整的局部动态避障。

## 速度限制与降速的思路

速度处理分为控制器内的跟踪规则，以及后级 Nav2 / ros2_control 的现成机制：

| 位置 | 当前规则或配置 | 目的 |
| --- | --- | --- |
| 控制器：距离比例项 | `v = min(0.4 * distance_error, 0.1)` | 距离较大时限制最高前进速度；接近跟踪点时减小速度 |
| 控制器：角速度限幅 | `omega` 限制在 `[-1.0, 1.0] rad/s` | 限制 PID 产生的转向指令幅度 |
| 控制器：大转角降速 | `abs(angle_error) > 0.5 rad` 时，线速度乘以 `0.5` | 朝向误差较大时降低前进速度，给转向留出时间 |
| 控制器：跟踪点停止阈值 | 距当前跟踪点小于 `0.1 m` 时输出零速度 | 停止条件；当前仍需与最终目标判定进一步协调 |
| Nav2 速度平滑器 | 速度范围 `vx ∈ [-0.26, 0.26] m/s`、`wz ∈ [-1.0, 1.0] rad/s`；线/角加速度上限分别为 `2.5 m/s²`、`3.2 rad/s²` | 对输出速度及其变化率进行约束 |
| 超时配置 | 平滑器 `velocity_timeout = 1.0 s`；底盘 `cmd_vel_timeout = 0.5 s` | 在指令中断时触发各层的停止处理 |

控制器的前进速度上限为 `0.1 m/s`，后级平滑器配置的 `0.26 m/s` 是另一层上限，不能将其写成该控制器实际请求的巡航速度。

当前 `setSpeedLimit()` 为空实现，因此“固定速度限幅”和“随朝向误差降速”已经存在，但该插件尚未通过 Nav2 的动态限速回调调整上限。速度平滑器和底盘超时处理来自现成框架，本项目对它们进行参数配置，不将其描述为自研算法。

## 环境与依赖

目标环境为 Ubuntu 22.04、ROS 2 Humble、Gazebo Classic 和 RViz2。

```bash
sudo apt update
sudo apt install -y \
  ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
  ros-humble-ros2-controllers ros-humble-xacro \
  ros-humble-robot-state-publisher \
  python3-colcon-common-extensions python3-rosdep
```

## 独立编译

将整个 `fishbot_nav2_sim/` 放在 `ROS2_navigation` 仓库根目录下。在新终端中进入本目录：

```bash
cd /你的路径/ROS2_navigation/fishbot_nav2_sim
source /opt/ros/humble/setup.bash

# 首次使用 rosdep 时先执行一次 sudo rosdep init。
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -y

colcon build --base-paths src --symlink-install
source install/setup.bash
```

目录根部的 `COLCON_IGNORE` 用于让外层真实小车工作空间跳过整个仿真目录。编译仿真时务必显式指定 `--base-paths src`，从内部 `src/` 发现这四个包。

## 运行基础导航

以下两个终端使用同一个 `ROS_DOMAIN_ID=42`，便于将仿真与其他 ROS 工程分开运行。

终端一：启动仿真、机器人模型和差速控制器。

```bash
cd /你的路径/ROS2_navigation/fishbot_nav2_sim
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=42
ros2 launch fishbot_description gazebo_sim.launch.py
```

终端二：启动地图、AMCL、Nav2 和 RViz。

```bash
cd /你的路径/ROS2_navigation/fishbot_nav2_sim
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=42
ros2 launch fishbot_navigation2 navigation2.launch.py use_sim_time:=true
```

在 RViz 中：

1. 等待地图、机器人和激光数据显示。
2. 使用 **2D Pose Estimate** 在地图上设置机器人的实际初始位置与朝向。
3. 使用 **Nav2 Goal** 选择可通行区域中的目标位置与朝向。
4. 观察全局路径、速度指令和机器人的实际运动。

## 当前实现边界

本次整理保持原有算法代码和导航参数，不将文件整理视为已经完成算法修复或仿真验证：

- 规划器当前只进行节点碰撞检查，连接线段未完整检测；地图边界外的点也未被可靠拒绝。
- 进入 `goal_radius` 后即结束规划，没有补齐请求的精确目标；路径点朝向统一设为零方向。
- 路径跟踪没有独立的终点朝向调整阶段；接近跟踪点时会直接停止。
- Nav2 控制调用频率为 `20 Hz`，PID 内部默认按 `10 Hz` 计算时间步长。
- URDF 左右轮中心间距为 `0.20 m`，差速控制器参数为 `0.17 m`，需要核对和统一。
- `setSpeedLimit()` 尚为空实现；RRT* 重连过程还需要完善后代代价更新和临时节点内存管理。

现阶段适合用于理解 Nav2 插件机制和观察规划、跟踪行为，不应把首条路径或一次成功到达当作稳定避障、精确终点控制的验证结果。

## Git 提交范围

在外层 `ROS2_navigation` 仓库根目录执行：

```bash
git add fishbot_nav2_sim/
git diff --cached --stat
git commit -m "Add standalone Nav2 simulation and learning notes"
git push
```

本目录的 `.gitignore` 已排除 `build/`、`install/`、`log/` 等生成内容。地图 `room.pgm` / `room.yaml`、Gazebo 场景、插件 XML 和原许可证属于必要资源，应随源码提交。

如需在外层仓库 README 中增加入口，可加入：

```markdown
## 独立 Nav2 仿真实验

见 [fishbot_nav2_sim](fishbot_nav2_sim/README.md)：基于 FishROS 示例基础工程，
使用 RRT* 式全局规划与距离比例 / 角度 PID 路径跟踪进行已知地图导航实验。
```
