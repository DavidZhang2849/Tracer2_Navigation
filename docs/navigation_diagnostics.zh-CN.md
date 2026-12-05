# 路径规划与导航失败排查

机器人已启动定位和 Nav2 后，另开终端运行检查。检查程序订阅话题和 TF，并查询生命周期状态。诊断 RViz 的 **Publish Point** 仅向 `/navigation_check/clicked_point` 发布坐标。文末的可选试算只向全局规划器请求路径。

## 运行检查

首次安装新入口时，在工作区根目录构建一次。正在运行的机器人节点可继续运行。

```bash
cd /home/steno/agilex_tracer_ros2_ws
source src/tracer_navigation/scripts/setup.bash
colcon build --symlink-install --packages-select tracer_navigation
source src/tracer_navigation/scripts/setup.bash
ros2 run tracer_navigation navigation_check --duration 10
```

使用与机器人相同的 `ROS_DOMAIN_ID`、RMW 和 DDS 配置。启动时指定了自定义硬件 YAML，就传入同一个 `--hardware-config /path/to/hardware.yaml`。仿真使用 `--use-sim-time`。检查默认将时间戳与当前 ROS 时钟相差超过 2 秒判为异常，可用 `--max-age` 改变诊断阈值。动态话题还要求采样期间时间戳前进，估算频率包含 DDS 发现时间。退出码 1 表示有 `FAIL`，退出码 0 表示自动检查通过，仍需按下表观察几何现象。

仓库源码可直接运行，适合机器人已经启动且暂时无需重建时使用。

```bash
cd /home/steno/agilex_tracer_ros2_ws/src/tracer_navigation
source scripts/setup.bash
python3 -m tracer_navigation.navigation_check --hardware-config config/hardware.yaml --duration 10
rviz2 -d rviz/navigation_diagnostics.rviz
```

已构建的环境也可用下面的命令打开同一份 RViz 配置。

```bash
rviz2 -d "$(ros2 pkg prefix --share tracer_navigation)/rviz/navigation_diagnostics.rviz"
```

诊断 RViz 默认使用 `map`，显示蓝色 PCD、橙色实时点云、定位位姿、TF 和机器人模型。代价图、过滤点云与体素可按需勾选。使用自定义硬件配置时，在 RViz 中同步调整 Fixed Frame、TF Frames、两个点云 Display 的 Topic。仿真中给 RViz 命令追加 `--ros-args -p use_sim_time:=true`。

## 从定位到体素逐项确认

| 顺序 | 自动检查 | RViz 操作与人工观测 |
| --- | --- | --- |
| 1. 定位更新与点云配准 | 检查 `/alignment_status`、定位位姿的时间戳与最新状态，打印窗口内状态计数、fitness 范围、最近的有效阈值和连续拒绝数。确认晚加入仍能收到 `/initial_map`。 | 展开 **Localization**，比较蓝色 **Offline PCD** 和橙色 **Live MID360**。选墙角、门框等固定特征，查看是否持续重合、是否整体平移或旋转、车静止时位姿是否跳动。查看 `fitness_score` 相对 `effective_score_threshold` 的变化，并同时记录 `has_converged`、`consecutive_rejected_updates`、`accepted_gap_sec`、`correction_translation_m`、`correction_yaw_deg`。位姿话题持续刷新时也要独立判断 NDT 是否持续接受观测。 |
| 2. TF2 链与雷达外参 | 检查 `base_link -> livox_frame`、`odom -> base_link`、`map -> odom`、`map -> base_link`，显示动态边时间戳与扫描时刻到三个目标帧的成功次数。 | 展开 **Robot and TF**。用 `tf2_echo base_link livox_frame` 核对实装平移和姿态。当前硬件 YAML 的预期平移是 `(0.252, 0, 0.236) m`，RPY 均为 0。检查传感器轴向、安装俯仰以及离地参考。定位节点负责 `map -> odom`，底盘负责 `odom -> base_link`，`tracer_lidar_tf` 负责静态雷达外参。脚本列出 `/tf` 与 `/tf_static` 的话题端点，逐条边的归属需结合节点和启动日志确认。 |
| 3. 车体自反射 | 检查原始和过滤点云的数据量、帧和时间戳，确认两个 costmap 正在订阅过滤话题。 | 将 **Fixed Frame** 切成 `base_link`，暂时关闭离线 PCD 和两张代价图，打开绿色 **Filtered Obstacles**，在车旁放大并交替开关两种点云。对照模型和 **Local Footprint**，检查底盘边沿、雷达支架、线束和上装附近是否有贴住车体的点。用 **Select** 看点坐标，记录点簇的 X/Y/Z 和是否仍出现在绿色点云中。若实车已在受控测试中移动，可对比点簇是否仍固定在车体坐标附近。 |
| 4. 体素与规划 | 检查 Nav2 生命周期、两个 costmap 和 `/local_costmap/voxel_grid` 的更新，输出体素尺寸和分辨率。读取车体中心在静态地图与代价图中的栅格值，可加 `--goal X Y` 读取目标在静态图和全局代价图中的栅格值。 | 将 **Fixed Frame** 切回 `map`。先开 **Marked Voxels** 和 **Local Costmap**，观察假障碍是否从车体附近延伸到 footprint、膨胀区是否堵住通道、移走真实障碍后标记是否消失。再分别开 **Static Map** 和 **Global Costmap**，比较起终点、门口和狭窄通道的占据、未知区及膨胀。已执行导航时对照 **Global Plan**、**Local Plan** 和故障日志。 |

当前硬件 YAML 的过滤高度是 `0.08 <= Z(base_link) <= 1.50 m`，这是高度筛选。该高度内的车体反射仍可能进入输出，是否被 costmap 标记还取决于相对雷达原点的距离等条件。定位继续使用原始 `/livox/lidar`，其近点筛选另看定位的 `scan_min_range`。机器人矩形 footprint 配置为 0.610 m × 0.702 m，现场还需对照实际外廓、突出部件和生效的 `footprint_padding`。

局部 costmap 在 `odom` 下使用体素层和 InflationLayer。安装 STVL 时，局部体素默认从最后一次观测起保留 1.5 秒，诊断读取 `/local_costmap/voxel_marked_cloud`。原 VoxelLayer 模式则读取 `/local_costmap/voxel_grid`，依靠射线清除。全局 costmap 在 `map` 下使用 StaticLayer、ObstacleLayer 和 InflationLayer，当前全局 NavFn 使用全局代价图。全局试算成功后仍需观察局部图是否堵塞控制器的可行轨迹。Nav2 原始代价中 253 是内切膨胀障碍，254 是致命障碍，255 是未知，1–252 是非零代价。静态占据栅格使用 0–100 和 -1，100 表示占据，-1 表示未知。脚本在 XY 单点采样，通道宽度、整车轮廓及规划器的目标容差仍需结合 RViz 和试算判断。

## 读取现场生效参数

```bash
ros2 node info /lidar_localization
ros2 topic info /tf -v
ros2 topic info /tf_static -v
ros2 run tf2_ros tf2_echo base_link livox_frame
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo map odom
```

```bash
ros2 param dump /lidar_localization
ros2 param dump /obstacle_height_filter
ros2 param dump /local_costmap/local_costmap
ros2 param dump /global_costmap/global_costmap
ros2 param dump /planner_server
ros2 param dump /controller_server
```

| 节点 | 优先记录的参数 |
| --- | --- |
| `/lidar_localization` | `map_path`、`registration_method`、`score_threshold`、`reject_above_score_threshold`、`scan_min_range`、`scan_max_range`、`ndt_resolution`。仓库 NDT 配置的常规分数阈值为 6.0，实际匹配还要看诊断里的有效阈值和拒绝原因。 |
| `/obstacle_height_filter` | `input_topic`、`output_topic`、`base_frame`、`min_height`、`max_height`、`transform_timeout`。 |
| 局部和全局代价地图 | `global_frame`、`robot_base_frame`、`transform_tolerance`、`footprint`、`footprint_padding`、`resolution`、`inflation_layer.inflation_radius`、`inflation_layer.cost_scaling_factor`。局部图另看 `voxel_layer.publish_voxel_map`、`origin_z`、`z_resolution`、`z_voxels`、`mark_threshold`。两个图分别查看 `voxel_layer.pointcloud.*`、`obstacle_layer.pointcloud.*` 中的 `topic`、`marking`、`clearing`、`obstacle_min_range`、`obstacle_max_range`、`raytrace_min_range` 和 `raytrace_max_range`。 |
| `/planner_server` 和 `/controller_server` | `GridBased.allow_unknown`、`GridBased.tolerance`、`FollowPath.sim_time`、`failure_tolerance`、`progress_checker.required_movement_radius`、`progress_checker.movement_time_allowance`。 |

## 对原故障目标单独试算全局路径

在 **Fixed Frame = map** 时，用诊断 RViz 的 **Publish Point** 读取原目标坐标。先启动下面的监听命令，再点目标。

```bash
ros2 topic echo /navigation_check/clicked_point --once
```

等当前导航任务结束后再单独试算，以免与正在执行的任务同时请求同一规划器。将示例 X、Y 替换成故障目标的实际坐标。若原目标有朝向要求，用其四元数替换示例的单位四元数。

```bash
x=1.25
y=-0.60
ros2 run tracer_navigation navigation_check --duration 10 --goal "$x" "$y"
ros2 action send_goal /compute_path_to_pose nav2_msgs/action/ComputePathToPose \
  "{goal: {header: {frame_id: map}, pose: {position: {x: ${x}, y: ${y}, z: 0.0}, orientation: {w: 1.0}}}, planner_id: GridBased, use_start: false}"
```

`use_start: false` 使用规划器当前从 TF 获取的起点。如果规划失败，记录规划节点日志、目标坐标以及同一时刻的全局代价图。规划成功时查看 `/plan` 与全局代价图的位置关系。如果全局试算成功但原导航失败，对照故障时刻的局部图、控制器日志和已有运行中的 `/cmd_vel_nav -> /cmd_vel`，区分控制器未生成可行速度、平滑器未转发或底盘未跟随。
