# 来源与本项目定制范围

本目录由 Jiarun Shi 的本地 ROS 2 导航学习工程整理为独立仿真工作空间。本文区分基础工程参考、本项目中的定制实现，以及本次为便于独立编译所作的整理。

## 基础工程与框架参考

| 参考来源 | 本目录中对应的内容 | 说明 |
| --- | --- | --- |
| [FishROS / ros2_patrol_robot](https://github.com/fishros/ros2_patrol_robot) | FishBot 描述与 Nav2 导航配置的基础工程 | 原项目还包含巡检业务；本目录只保留基础导航所需部分 |
| [FishROS / ros2bookcode](https://github.com/fishros/ros2bookcode) | 机器人建模、仿真、导航和自定义 Nav2 插件的学习参考 | 为《ROS 2 机器人开发：从入门到实践》配套代码 |
| [Navigation2](https://github.com/ros-navigation/navigation2) | `nav2_core` 插件接口、AMCL、代价地图、行为树及导航服务器 | 作为系统依赖使用，不复制整个导航框架 |
| [ros2_control](https://github.com/ros-controls/ros2_control) / [ros2_controllers](https://github.com/ros-controls/ros2_controllers) | 仿真硬件接口、关节状态与差速控制 | 作为系统依赖使用 |

以上链接说明基础工程与学习参考，并非逐文件、逐提交的上游差异审计。当前保留了导入代码中原有的维护者和许可字段，不将全部基础代码归为项目作者独立编写。

## 本项目中的定制思想

### `nav2_custom_planner`

在 `nav2_core::GlobalPlanner` 接口上实现带目标偏置的采样树搜索，采用 RRT* 的邻域选父和重连思路，以累计欧氏距离作为代价。首次进入目标邻域后输出路径。

定制重点是采样扩展、父节点选择、重连和 Nav2 生命周期集成。RRT* 是已有公开方法；当前实现也未具备完整 RRT* 工程实现的全部检查和优化。

### `nav2_custom_controller`

在 `nav2_core::Controller` 接口上实现路径裁剪和目标点选择。线速度由距离比例项决定，角速度由航向误差的 PID 决定，并加入速度饱和与大角度误差时的降速规则。

定制重点是误差定义、控制律、限幅和路径跟踪流程。PID 是已有控制方法，该实现不等价于 DWB 的候选轨迹打分，也不包含完整的局部避障功能。

已有控制规则还包括固定线 / 角速度限幅，以及大转角误差时将线速度减半。Nav2 速度平滑器的速度、加速度和超时参数属于框架配置；插件的 `setSpeedLimit()` 动态限速回调尚未实现。

## 本次目录整理的改动

- 收录四个基础导航包，排除巡检、语音、拍照以及独立应用调用示例。
- 精简 `fishbot_description` 中未使用的建模和机械臂示例；保留当前 Xacro 引用的模型、传感器及 Gazebo 资源。
- 补充四个包的直接构建或运行依赖；为两个 C++ 插件显式启用 C++17。
- 添加独立编译、运行、来源说明和 Git 提交范围文档。
- 添加 `.gitignore` 和外层工作空间隔离标记 `COLCON_IGNORE`。
- 规划器 / 控制器的 `.cpp`、`.hpp`，以及保留的 `.yaml`、`.xacro` 和地图文件均保持原始内容；本次未修复 README 中列出的算法或参数问题。

## 许可证信息

`src/fishbot_description/LICENSE` 和该包中原有的 `Apache-2.0` 声明已保留。其他包的导入元数据仍有 `TODO: License declaration` 占位，因此本次没有为整个目录新增一个统一许可证，也没有把所有来源代码重新声明为项目作者所有。

后续若明确上游版本和各文件授权，可据此补充相应许可说明；来源致谢本身不替代原许可证要求。

## 验证范围

已检查本目录的 Python 语法、XML / YAML 格式、活动 Xacro 引用、地图文件引用、插件注册与构建目标的一致性，以及整理前后算法源文件的一致性。

当前整理环境为 Windows，未执行 Ubuntu / ROS 2 下的 `colcon build`，也未启动 Gazebo 或进行导航到达率测试。
