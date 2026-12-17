# MARSIM 森林往返建图测试

## 实时手动仿真

要观察两个滑窗，可用 `roslaunch boundary_mapping forest_live.launch fine_grid:=true`。详见[观测分类、RViz 图层和双分辨率测试](OBSERVATION_MANAGER.md)。

在 `ros1_noetic` 容器内执行。首次编译或修改 C++ 后执行 `catkin_make`，日常启动可跳过编译。需要可用的 X11 显示、OpenGL 3.3 和 python3-tk。默认从相邻的 `ripneon_ws/vendor/marsim_render` 编译渲染器，也可以在编译时传入 `-DMARSIM_ROOT=/渲染器源码路径`。找不到该依赖时仅构建建图与回放功能。

```bash
cd /root/ws/diff_core
source /opt/ros/noetic/setup.bash
catkin_make -j3 -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11473
roslaunch boundary_mapping forest_live.launch
```

[实时节点](src/boundary_mapping/simulation/forest_live.cpp) 用 MARSIM 加载森林，按当前模拟位姿以 10 Hz 为目标频率渲染世界系回波。起点为 (0, 0, 2) m，初始机头沿 +X。渲染结果 `/forest_sim/cloud` 和理想位姿 `/forest_sim/odom` 使用同一个时间戳。仿真采用速度积分与偏航控制，只限制场景边界，不含动力学、避障、树木碰撞检测和定位漂移。穿过树木时可能出现不符合真实飞行的观测。

点击 [MARSIM 控制面板](src/boundary_mapping/simulation/forest_control.py) 后使用键盘，或直接用鼠标按住按钮。松键、面板失焦或控制消息中断超过 0.3 s 后悬停。关闭控制面板或 RViz、在启动终端按 Ctrl+C 都会退出这次仿真。

| 按键 | 动作 |
|---|---|
| W / S | 机头方向前进 / 后退，初始速度 2 m/s |
| A / D | 向机体左侧 / 右侧平移 |
| R / F | 上升 / 下降 |
| Q / E | 左转 / 右转 |
| 空格 | 按住制动 |

默认 MID-360，追加 `lidar:=2` 切换到通用 360°。追加 `control:=false` 可以自行向 `/forest_sim/cmd_vel` 连续发送机体系 `geometry_msgs/Twist`。每次启动默认新建临时历史库，在同一 master 下用 `rosparam get /boundary_mapping/database` 查询位置。需要跨次恢复时可追加 `database:=/tmp/my_forest.sqlite` 复用同一路径。

**观察滑窗**。在 [RViz](src/boundary_mapping/launch/forest_live.rviz) 中，红色箭头为机头，粉色线为近期轨迹，紫色线框为当前实际窗口。黄色 `Local map → Occupied` 随窗口滚动，青色 `History → Global occupied` 通过 `/boundary_mapping/global_occupied` 每秒从历史块恢复一次，重叠时黄色格会遮住较小的青色格，可单独关闭局部层。全局显示最多 30 万个占据格，超限时输出警告，历史存储不受此限制。自由格与 Frontier 图层默认关闭，带 Nearby 的图层只读窗口外扩一圈的历史。大场景可关闭全局显示，避免扫描全库。

沿初始航向按 W 约 5 秒，观察 X 窗口从 [−8, 12) 先后移动至 [−4, 16)、[0, 20) m。松开后按 S 返回，日志的 `shift=1` 表示窗口切换，`restored` 是当次重新载入的历史格数。实测键盘前进至 X 约 9.4 m，局部最小占据 X 为 0.125 m，全局最小占据 X 为 −7.875 m。返回时两次恢复 11,713 和 5,704 格。渲染时刻和手动移动速度会影响确切格数。

在 `Sensing` 中打开按高度着色的原始扫描，在 `Local map` 中勾选 `Weak evidence` 对照尚未确认的正向证据。两种森林演示都提供 `world → forest_body`，默认相机始终可自由移动。见[图层说明和实测截图](MAPPING_REVIEW.md#rviz-调试方法)。

## 固定路线录包对照

本测试检查从扫描、位姿到局部概率、历史分类和六向 Frontier 的完整链路。先看第 34 帧的前两幅图。在紫色虚线框左侧，局部层已经释放旧块，历史层还能查询到出发区域的空闲格、树干和前沿。第 61 帧返回后，右侧移出窗口的区域同样保留。

![两种扫描模式下的局部和历史地图](results/forest/forest.png)

## 从头复跑

在宿主机执行以下命令。脚本会在运行中的 `ros1_noetic` 容器里创建临时 catkin 工作空间，编译和运行三个核心测试，调用 MARSIM 生成扫描，写两份 rosbag，回放建图，再在宿主机验证和出图。离线过程无需启动 ROS master。

```bash
cd /home/diffbot/ros1_ws/diff_core/src/Mapping_ws
python3 run_forest.py
```

[脚本](run_forest.py) 默认输出到 `runs/forest-日期-时间`，最后一行打印路径。`--out` 指定一个新目录，`--no-bags` 节省磁盘空间但不能再用本次输出做 RViz 回放。可用 `--container` 和 `--renderer` 修改容器和渲染器路径。容器里需要 Noetic、catkin、C++17、SQLite3、Eigen、PCL、OpenCV、GLFW、GLEW、OpenGL、OpenMP、yaml-cpp、Xvfb 和 xauth。宿主机使用 Python 3、NumPy、SciPy、matplotlib 和中文字体。

- [场景](src/boundary_mapping/simulation/pcd/forest.pcd) 是参考工程 `ripneon_ws/vendor/marsim_render/pcd/forest.pcd` 的副本，281,253 个 XYZI 点。[仿真构建](src/boundary_mapping/simulation/CMakeLists.txt) 检查 SHA-256，渲染器源码和扫描模式文件直接引用容器内的 `/root/ws/ripneon_ws/vendor/marsim_render`，未复制整个依赖。核心建图包独立于 MARSIM。
- [生成器](src/boundary_mapping/simulation/marsim_forest.cpp) 沿用 `ripneon_ws/testbench/forest_block_bench.cpp` 的[路线](src/boundary_mapping/simulation/forest_route.txt)与[通用 360°](src/boundary_mapping/simulation/forest_2.yaml)、[MID-360](src/boundary_mapping/simulation/forest_3.yaml) 配置。25 个位置，先静止 10 帧，沿路线前进到第 34 帧的 (5.5, 0, 2) m，再原路返回并停留。以 10 Hz 时间戳写入 61 对世界系 `/cloud_registered` 和 `/Odometry`，旋转为单位四元数，雷达与机体原点重合。建图只读取扫描和位姿。
- `lidar2_reference.csv` 和 `lidar3_reference.csv` 的帧号、点数和 XYZ 浮点位哈希取自 `ripneon_ws/results_block_skip/lidar{2,3}_block2_stats1_rep1/frames.csv`。本机 Xvfb 和 llvmpipe 下 122 帧全部一致。其他 OpenGL 实现可能产生微小差异，脚本会警告并报告 `cloud_match`，应单独确认该数值。

## ROS1 和 RViz 回放

本机已生成 `src/Mapping_ws/runs/forest/lidar3/forest.bag` 和 `src/Mapping_ws/runs/forest/lidar2/forest.bag`，路径相对于 `diff_core`。在 Noetic 容器中从根目录统一编译。已编译时可以跳过 `catkin_make`。选用独立的本地 ROS master，避免测试回放影响其他系统。

```bash
cd /root/ws/diff_core
source /opt/ros/noetic/setup.bash
catkin_make -j3 -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11473
roslaunch boundary_mapping forest_demo.launch
```

默认启动 MID-360 回放、建图节点和 RViz，以 0.5 倍速播放。每次启动自动创建独立的 `/tmp/forest_history_*.sqlite`，运行中可用 `rosparam get /boundary_mapping/database` 查看实际位置。可追加 `database:=/绝对路径/历史库.sqlite` 指定库，也可用 `bag:=/绝对路径/forest.bag` 指定新录包。无图形显示时追加 `rviz:=false`。若缺少本机录包，可按上一节执行 `python3 run_forest.py` 后用 `bag:=` 传入输出路径。

[启动文件](src/boundary_mapping/launch/forest_demo.launch) 使用 0.2 m 盲区、12 m 量程、0.25 m 分辨率和 32 块缓存。追加 `lidar:=2` 即可观察通用 360°。在 [RViz 配置](src/boundary_mapping/launch/forest.rviz) 中开关以下 `/boundary_mapping/` 图层，坐标系为 `world`。

| 话题后缀 | 内容 |
|---|---|
| `occupied`、`free` | 局部窗口内当前的占据、空闲格心 |
| `weak_occupied` | 0 < log-odds < 占据阈值的格心 |
| `global_occupied` | 低频全局占据显示，最多 30 万格 |
| `window` | 以独立命名空间显示窗口、机头和轨迹 |
| `frontier` | 从历史分类恢复的前沿空闲格心，裁剪至局部窗口 |
| `history_occupied`、`history_free`、`history_frontier` | 沿各轴正负方向向外扩展一块的历史显示区域，避免逐帧发布整库 |

观察日志中的 `shift` 和 `restored`。第 27 帧窗口沿 X 前移 4 m，第 42 帧返回，历史段重载到新进入的槽。回放结束后节点保留，按 Ctrl+C 退出。两种模式均在独立 ROS master 下完成了话题回放，在线与离线库按块比较坐标、编码、前沿面数一致。通用 360° 也验证了上述启动文件和 RViz 订阅。

## 验证方法与实测结果

[逐帧校验器](src/boundary_mapping/tests/forest_audit.hpp) 仅在离线回放 `--forest` 时启用。它按射线与格平面交点排序并取区间中点，独立计算每格命中和穿越次数，逐帧比对窗口内 307,200 个格的 log-odds。每帧重新打开一个零块缓存的历史读取器，比对历史三态和六向前沿。小范围稠密参考数组只用于测试。[分析脚本](analysis/forest_report.py) 另用 Python 解码历史库、核对切片与索引，导出最终占据格心。下表取自[本次归档](results/forest/summary.json)。

| 指标 | 通用 360° | MID-360 |
|---|---:|---:|
| 输入点数 | 4,632,104 | 452,526 |
| 返回时重载的历史格 | 10,368 | 5,673 |
| 最终局部空闲 / 占据 | 67,846 / 14,567 | 46,529 / 6,396 |
| 最终历史空闲 / 占据 | 71,168 / 15,825 | 48,290 / 6,949 |
| 最终窗口外已知格 | 3,533 | 1,537 |
| 历史块 / 六向前沿面 | 67 / 35,479 | 44 / 35,326 |
| 边界净载荷 / SQLite 主文件 | 41,907 B / 136 KiB | 33,034 B / 112 KiB |
| 局部概率 / 历史分类 / 前沿方向不一致次数 | 0 / 0 / 0 | 0 / 0 / 0 |
| 单帧建图 P50 / P95 / 最大值，ms | 32.336 / 72.574 / 113.499 | 4.958 / 5.547 / 7.438 |
| 射线遍历 P95 / 历史更新 P95，ms | 28.640 / 44.430 | 2.975 / 2.694 |
| 历史占据格心到最近场景采样点 P50 / P95，m | 0.1284 / 0.2608 | 0.1306 / 0.2343 |

- `frames.csv` 以 1 为起始帧号，`scans.csv` 与 `audit.csv` 从 0 开始。`outside` 直接统计窗口外已知格。窗口内局部退回不确定状态时，历史仍保留上次确认值，不能直接用历史总数减局部总数推算窗口外数量。前沿面有方向，一格可对应多个面。图中仅标出水平面内的前沿。
- `ms` 包括滑窗、射线、融合和同步历史提交，不含渲染、消息解析、审计、切片和发布。本次通用 360° 有一帧超过 100 ms，历史提交存在长尾。缓存淘汰次数包含查询流量。32 块解码后的分类位图共 32 KiB，另有索引、事务工作集、SQLite 页缓存、局部概率数组和当前帧计数器。历史文件随探索范围增长。
- [通用 360° 占据点云](results/forest/lidar2/occupied.pcd) 与 [MID-360 占据点云](results/forest/lidar3/occupied.pcd) 可在 CloudCompare 中与场景叠加，`intensity` 为到最近场景点的距离，单位为米。此距离仅用于检查几何对齐。仿真使用已知位姿，未测试定位漂移、控制闭环或障碍物漏检率。

