# 小车建图与 NoMaD 数据采集

## 数据保存位置

运行时使用小车本地磁盘路径 `/home/wheeltec/robot_data`。开发电脑上的
`/home/sjr/wheeltec_remote` 只是远程工作区的挂载点，不能写进 ROS 参数。

每次启动创建一个独立会话：

```text
/home/wheeltec/robot_data/sessions/<session_name>/
├── session.json
├── database/rtabmap.db
├── dataset/trajectory_0001/
│   ├── 0.jpg, 1.jpg, ...
│   ├── frames.jsonl
│   ├── traj_data.pkl
│   └── manifest.json
├── nav2_map/map.yaml + map.pgm
└── topology/topology.json + images/*.jpg
```

`topology.json` 使用 RTAB-Map 节点 ID、优化后的 `map` 位姿和该节点保存的
RGB 图像；训练轨迹使用同步的 `/odom_combined` 位姿作为动作标签。

## 启动和结束

```bash
cd /home/wheeltec/wheeltec_ros2
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  wheeltec_nomad_nav
source install/setup.bash

ros2 launch wheeltec_nomad_nav mapping_collect.launch.py \
  session_name:=lab_001 trajectory_name:=trajectory_0001
```

另开终端控制小车：

```bash
source /opt/ros/humble/setup.bash
source /home/wheeltec/wheeltec_ros2/install/setup.bash
ros2 run wheeltec_robot_keyboard wheeltec_keyboard
```

结束时先让小车停稳。在另一个终端执行完整落盘和导出：

```bash
ros2 run wheeltec_nomad_nav nomad_finalize_mapping_session \
  /home/wheeltec/robot_data/sessions/lab_001
```

命令成功后，回到建图终端按一次 `Ctrl-C`，等待 RTAB-Map 自己退出。禁止
`killall`、`SIGKILL` 和直接断电。

建图不停止、只结束当前轨迹并新建下一条时，先让小车停稳，然后执行：

```bash
ros2 service call /nomad_trajectory_collector/next_trajectory \
  std_srvs/srv/Trigger '{}'
```

当前 `trajectory_0001` 会完整落盘，随后自动开始 `trajectory_0002`；继续调用
会创建 `trajectory_0003`。RTAB-Map 建图和数据库不会重启。看到
`success: true` 后再继续驾驶。

验证轨迹：

```bash
ros2 run wheeltec_nomad_nav nomad_dataset_validator \
  /home/wheeltec/robot_data/sessions/lab_001/dataset \
  --context-size 3 --prediction-horizon 8
```

## 采集要求

- RGB 话题必须持续发布，默认 `/camera/color/image_raw`；分辨率和相机安装位姿
  在整个数据集内保持不变。
- `/odom_combined` 必须连续，不能在同一轨迹中清零、跳变或重启。发生重启必须
  创建新的 session/trajectory。
- 默认采样率 4 Hz，图像与里程计时间差必须不超过 0.05 秒。8 步预测范围对应
  约 2 秒。
- 当前配置检测到单帧平移大于 0.75 m 或旋转大于 1.5 rad 会立即封存轨迹；
  建议平稳驾驶约 0.2--0.6 m/s，避免急转、振动和运动模糊。
- 每条轨迹理论上至少需要 12 帧；实际建议每条连续行驶 2--10 分钟，并采集
  多条路线、双向行驶、直线、左右转弯、窄通道和不同照明。
- 避免长时间原地静止和大量重复画面；采集后检查验证器报告的
  `stationary_pct`、丢帧、图像序列和有效训练样本数量。
- 建图期间保持相机、激光雷达和轮式里程计时间同步，回环区域应从不同方向
  多次经过，但不要搬动相机或雷达。
- 开始前用 `df -h /home/wheeltec` 检查磁盘；完成后备份整个 session 目录，
  不要只复制 `.db`。
