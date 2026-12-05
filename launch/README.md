# 启动入口与环境说明

分步执行命令见[根 README](../README.md#执行命令)。各入口接收的参数可用 `ros2 launch tracer_navigation <文件名> --show-args` 查看。

## 环境加载顺序

此入口依次加载 ROS、Livox、FAST-LIO、定位和本工作区；各工作区使用
`install/local_setup.bash`，避免 `install/setup.bash` 回放构建时记录的旧工作区。
定位脚本通过临时指定 `LIDAR_LOCALIZATION_OVERLAY` 保留本地库环境，同时跳过
定位工作区的历史加载链。无需重新创建已删除的 `husarion_rosbot_ws`、
`wpr_ros2_ws` 或向其他项目添加占位 setup 文件。

`--symlink-install` 使本包配置和启动文件的修改可直接生效。
新增文件、Python 入口或包依赖后重新构建。本包不配置网卡或自动启用 CAN；
继续使用已验证的硬件网络/CAN 初始化方式。

本机使用 Cyclone DDS。环境脚本在没有自定义 `CYCLONEDDS_URI` 时加载本包配置，
把自动 participant 最大索引从本机默认 9 增至 64，避免多进程导航启动失败。
如果已有自定义 DDS 配置，应把对应设置合并进去，并让所有终端使用相同配置。

## 组合启动与参数覆盖

先退出旧 quickstart、旧 Nav2 和重复的雷达/底盘节点。
此前的 standalone quickstart 发布 `map -> base_link`，不能与底盘的
`odom -> base_link` 一同充当导航 TF；请改用本包的定位入口。

底盘、雷达已经运行时：

```bash
ros2 launch tracer_navigation navigation.launch.py start_base:=false start_lidar:=false
```

若本包定位也已运行，使用 `nav2.launch.py`；也可以设置
`start_localization:=false`。不要将旧 standalone 定位当作这里要求的定位模式。

覆盖地图路径、硬件配置和显示设置：

```bash
ros2 launch tracer_navigation navigation.launch.py \
  map:=/home/steno/maps/home_new.pcd \
  map_yaml:=/home/steno/maps/nav2/home_new.yaml \
  hardware_config:=/home/steno/agilex_tracer_ros2_ws/src/tracer_navigation/config/hardware.yaml \
  rviz:=true
```

自动初始化可设 `auto_initialize:=false`，改用手动初始位姿。
比较原有 BBS 搜索时使用 `g2_candidate_source:=bbs`。默认的 `ndt_grid` 需要
重新构建 `~/lidarloc_ws` 中的 `lidar_localization_ros2`，启动日志会记录网格候选数、
最佳种子及粗、精配准的 fitness。
仅做启动配置检查可设 `autostart:=false`；查看全部入口参数可加 `--show-args`。

## FAST-LIO 建图拓扑与文件保存

分步建图先用 `mid360.launch.py xfer_format:=1` 启动 CustomMsg 雷达，再用 `mapping.launch.py start_lidar:=false` 启动 FAST-LIO。已有雷达关闭时，直接运行组合建图入口即可。

```bash
ros2 launch tracer_navigation mapping.launch.py
```

该入口使用 `xfer_format=1` 和 `preprocess.lidar_type=1`，保留逐点时间。
需要同时启动底盘可加 `start_base:=true`；雷达已运行 CustomMsg 驱动可加
`start_lidar:=false`。`map_output` 默认 `~/maps/fastlio_mapping.pcd`，可覆盖。

`/map_save` 使用指定的 `map_output`。FAST-LIO 退出时的扫描缓存保存仍由其原始
代码写到编译期 `ROOT_DIR/PCD/scans.pcd`；这个路径不受 `map_output` 控制。
FAST-LIO 的 `camera_init -> body` 是其建图坐标系，未把它硬拼为导航的轮式 odom。
