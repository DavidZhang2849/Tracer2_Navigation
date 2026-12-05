# RViz 显示

导航使用 [navigation.rviz](navigation.rviz)。查看定位、点云和代价图可用 [navigation_diagnostics.rviz](navigation_diagnostics.rviz)，操作步骤见[路径规划与导航失败排查](../docs/navigation_diagnostics.zh-CN.md)。

## 在 RViz 中显示机器人模型

构建后，`navigation.launch.py` 默认随定位启动模型发布器。
`localization.launch.py` 分步启动时也会发布 `/robot_description`。
导航 RViz 默认启用 **RobotModel**，通过 `map → odom → base_link` 将模型显示在地图上。
如果已经启动了模型发布器，可给定位或组合入口传入 `publish_robot_model:=false`。

只预览模型时，在已加载环境的终端运行：

```bash
ros2 launch tracer_navigation robot_model.launch.py
```

此入口以 `base_link` 为 RViz 固定坐标系，可脱离地图和底盘单独运行。
已有 RViz 时，加 `rviz:=false` 并添加 **RobotModel**，将 **Description Topic**
设为 `/robot_description`，**Durability Policy** 设为 **Transient Local**。

模型使用 `src/urdf` 的底盘、双层支架和 MID360 CAD 网格，以及本机 Humble 的
UR3 和 D455 描述包。AG-95 夹爪的描述包需另行准备，默认模型省略该夹爪。
模型默认用预设关节姿态显示 UR3。已有 UR3 驱动时，可传入
`model_joint_states:=/joint_states`，话题中的关节名需与模型的 `ur_arm_` 前缀一致。
点云继续使用 `hardware.yaml` 标定的 `livox_frame`，CAD 雷达外观沿用模型安装位置。

## 局部体素显示

默认开启局部体素发布。使用原 VoxelLayer 时，`nav2.launch.py` 自动启动
`/local_costmap/voxel_visualizer`，订阅 `/local_costmap/voxel_grid`
并转换为 `/local_costmap/voxel_marked_cloud`。RViz 的
`Controller → Local VoxelGrid` 默认启用，以 0.1 m 方块按高度着色显示占据体素，
无需额外运行转换命令；观察高度时可将 Views 切换为 Orbit。
分步启动定位和 Nav2 时也使用同一显示链路；仅启动定位时须等 Nav2 发布体素。
自定义 Nav2 配置若关闭 `voxel_layer` 或 `publish_voxel_map`，则不启动转换节点。

RViz 的 `Controller → Local VoxelGrid` 显示过滤后的占据体素；`MID360`
仍显示完整原始扫描。可另外添加 PointCloud2 `/navigation/obstacle_cloud`
对照过滤效果。重启 Nav2 会重建体素与代价地图，避免沿用旧天花板/地面标记。

STVL 直接发布 `/local_costmap/voxel_marked_cloud`。两种局部体素实现的配置见[局部体素衰减](../config/README.md#局部体素衰减)。
