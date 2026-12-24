# Planner_ws · ROS1 概率建图与探索历史

[全局分块前沿持久化与跨进程恢复](FRONTIER_HISTORY.md) · [重启与回访结果](results/beams/reopen.json) · [存储规模实测](results/beams/scale_after.csv)

[球坐标分流、多视点前沿与无回波实验](BEAM_FRONTIER.md) · [三视点效果图](results/beams/summary.png) · [直接启动](src/boundary_mapping/launch/beam_demo.launch)

[动态障碍物处理分析与横穿实验](DYNAMIC_OBSTACLES.md) · [逐帧对照数据](results/dynamic/crossing.csv)

[动态补位、固定 SIMD 对比与系统现状](SIMD_REFILL.md) · [SIMD 分层遍历与 block 对比](SIMD_RAYCAST.md) · [自由格批量更新与四模式实测](RAY_UPDATES.md) · [分层 Raycast 设计与双层对照](HIERARCHICAL_RAYCAST.md) · [观测证据与双分辨率设计](OBSERVATION_MANAGER.md) · [双层实测截图](results/observation/rviz.png) · [性能对照](results/observation/summary.json)

[建图优化复盘、RViz 图层与障碍物参数分析](MAPPING_REVIEW.md) · [实时 RViz 截图](results/forest/rviz_live.png)

## 实时手动建图

在 `ros1_noetic` 容器中从 `diff_core` 加载环境。使用 [forest_live.launch](src/boundary_mapping/launch/forest_live.launch) 直接渲染 `forest.pcd`。已有录包的对照回放仍使用 `forest_demo.launch`。同一个 ROS master 每次只启动其中一个。

```bash
cd /root/ws/diff_core
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11473
roslaunch boundary_mapping forest_live.launch
```

默认留存最近 4 帧观测。可追加 `fine_grid:=true` 开启 0.125 m 细窗，默认近场只走一次细格射线并同步更新粗格。分层默认 `ray_updates:=block`，按块合并观测。追加 `ray_updates:=simd` 可在支持 AVX-512F、BMI2 和 POPCNT 的 x86-64 上开启 8 路遍历，未支持的平台自动回退 `block`。同批射线长短差别极大时可以测试 `ray_updates:=simd_refill`，当前两组森林录包仍以固定 `simd` 更快。设置 `ray_updates:=direct` 可恢复逐次写入，`saturated` 和 `sorted` 可测试饱和提前返回与方向排序。追加 `hierarchical_raycast:=false` 可切回独立双层。展开 RViz 的 Observations 组，按需勾选 Frame hits、Clear votes、Behind returns 和 Fine occupied。

点击 **MARSIM | Forest control**，按住 W/S 前后、A/D 左右、R/F 升降、Q/E 左右转向。也可以长按面板按钮。松开后悬停，空格按住时制动。向前移动超过 8 m 后返回，对照紫色窗口内的黄色实时占据和窗口外的青色历史占据。[控制、图层与测试说明](FOREST_MAPPING.md#实时手动仿真)

[MARSIM 森林往返测试与 RViz 使用说明](FOREST_MAPPING.md) · [建图对比图](results/forest/forest.png) · [统计结果](results/forest/summary.json) · [一键复跑](run_forest.py)

在本机宿主的 Planner_ws 目录执行 `python3 run_forest.py`，会在 Noetic 容器里从 `forest.pcd` 生成通用 360° 与 MID-360 扫描并验证建图结果。

## 建图模块

| 目录 | 主要职责与接口 |
|---|---|
| [local_probability_map](src/boundary_mapping/mapping/local_probability_map) | `rolling_buffer` 按世界块坐标复用槽位，`raycast` 做三维 DDA，`probability_update` 合并同帧证据。已饱和空闲格跳过重复 miss 计数，位图只遍历有更新的格。 |
| [observation_manager](src/boundary_mapping/mapping/observation_manager) | 在概率计数前记录命中、穿越长度是否达标和更新前分类。按需查询遮挡以及最近多帧证据。 |
| [fine_obstacle_map](src/boundary_mapping/mapping/fine_obstacle_map) | 可选双倍线性分辨率的近场滑窗。独立融合，父格查询组合风险，历史仍仅由粗层提交。 |
| [global_history_map](src/boundary_mapping/mapping/global_history_map) | `block_hash` 将正负格坐标按向下取整分块，`boundary_codec` 以种子状态和 Z 轴跳变恢复各列，连续相同列可合并。`block_cache` 用哈希表与 LRU 限制常驻解码块数量，`history_storage` 在 SQLite 里用三轴复合主键存非空块。 |
| [frontier_manager](src/boundary_mapping/mapping/frontier_manager) | `frontier_extractor` 计算从 FREE 指向 UNKNOWN 的面，`frontier_index` 增量更新受影响的列和相邻块。`pending` 分页查块，`candidates` 恢复有向面，`frontier_task` 用 `attempted` 和 `ready` 管理重试。已尝试不等于已观测，面失效时删除对应记录。 |
| [map_manager](src/boundary_mapping/mapping/map_manager) | `cloud_callback` 配对扫描和里程计，`Mapper::integrate` 串联滑窗、射线、融合与提交。`map_sliding` 处理换入区，`map_query` 提供局部概率和前沿查询。调用方通过 `contains` 检查局部范围，分别使用 `local` 与 `historical` 查询实时分类和最近确认的历史分类。 |

[管理器头文件](src/boundary_mapping/mapping/map_manager/map_manager.hpp) · [历史接口](src/boundary_mapping/mapping/global_history_map/history_storage.hpp) · [单元测试与逐帧对照](src/boundary_mapping/tests)

## 录包与设计资料

[回放预览](results/aug04/preview.png) · [逐帧数据](results/aug04/frames.csv) · [历史库](results/aug04/history.sqlite) · [边界编码和接口](BOUNDARY_HISTORY_DESIGN.md) · [Frontier 状态设计](GLOBAL_FRONTIER_MEMORY.md) · [原有增量点云发布器分析](INCREMENTAL_MAP_ANALYSIS.md)

![第 1、50、72 帧的历史地图和局部窗口](results/aug04/preview.png)

## 定位侧为什么有增量地图

[FAST-LIO](../Localization_ws/src/FAST_LIO/src/laserMapping.cpp) 为配准维护 ikd-Tree，用邻域点拟合局部平面，更新状态估计。原工作空间还带有单独启动的 [incremental_map_publisher](../Localization_ws/src/incremental_map_publisher/launch/rolling_map_publisher.launch)。它订阅世界系点和里程计，将点量化为栅格，[首次命中才插入](../Localization_ws/src/incremental_map_publisher/include/rolling_map/grid_map.hpp#L19)，用于增量通信、去重和文件归档。它无法从未命中推导出已知空闲，也不在射线穿过时撤销原命中。保留了原始包、消息和启动路径，新的概率地图直接接上游完整扫描，不依赖增量通信话题。

## 运行链路

1. [ROS 入口](src/boundary_mapping/io/ros1/cloud_callback.cpp) 以完全相同的 header.stamp 配对 `/cloud_registered` 和 `/Odometry`。[点云解析](src/boundary_mapping/io/ros1/cloud_callback.hpp) 要求两个 header.frame_id 与配置的 world 一致，点为小端 float32 XYZ。雷达原点等于机体位置加姿态旋转后的雷达平移外参，世界系回波不重复变换。默认取 [mid360.yaml](../Localization_ws/src/FAST_LIO/config/mid360.yaml) 的平移，若实际标定或上游里程计参考点不同，需要同步配置。
2. [Mapper](src/boundary_mapping/mapping/map_manager/map_manager.cpp) 使用 5×5×3 个 16³ 块构成的固定环形窗口，默认 0.25 m，每次跨 4 m 的块边界移动，窗口物理尺寸 20×20×12 m。保留重叠块完整概率。仅新进入的槽先清空，再通过 `History::known` 恢复已确认段，以刚越过分类阈值的弱先验初始化。跳转后原历史不丢失。
3. DDA 从盲区外沿开始，真实回波端点才有 hit，量程或窗口外的回波只对截断前穿过的格贡献 miss。相邻格边界按半开区间处理，角点同时跨轴。输入必须是单次扫描的有效返回点，不能将未知含义的无回波占位点或累计点云当成真实 hit。
4. [批量更新](src/boundary_mapping/mapping/local_probability_map/probability_update.hpp) 每帧固定原始概率，采用本机 ROG 实现的命中优先策略。有 hit 时累加 `0.65 × hit次数`，否则累加 `−0.27 × miss次数`，log-odds 限幅 [−2,3]，小于 −0.4 判空闲，大于等于 0.9 判占据。单个初始命中仍不确定，两次命中即可确认，同帧重复点也会增加权重。该模型能缓解偶发误测，也会受相关噪声、外参或位姿偏差影响。对比测试未给出真实误检率。
5. [历史库](src/boundary_mapping/mapping/global_history_map/history_storage.cpp) 每帧只提交变为 FREE 或 OCCUPIED 的分类变化。中间不确定及窗口清空保留上次已确认历史。写入时更新相邻列、跨块六向前沿面数与尝试记录，历史不做第二遍 DDA。历史空闲不代表当前可安全通行。独立建图不启动规划。联合模式见[规划预览](README.md)，尚未接入 ESDF 和飞控。

## 构建与运行

在 ROS1 Noetic 容器中从 diff_core 根目录统一编译定位和建图包。运行时为不同地图、重定位坐标版本选择不同的数据库和 map_id。数据库父目录需存在，单个库只交给一个写入进程。

```bash
cd /root/ws/diff_core
source /opt/ros/noetic/setup.bash
catkin_make -j3 -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
(cd build && ctest --output-on-failure)
export ROS_MASTER_URI=http://127.0.0.1:11473
roslaunch boundary_mapping forest_demo.launch
```

接入定位时，在定位所在的 ROS master 上执行 `roslaunch boundary_mapping mapping.launch database:="$PWD/mission.sqlite" map_id:=mission01`。[启动配置](src/boundary_mapping/launch/mapping.launch) 支持 cloud、odom、lidar_translation、resolution、range、blind、cache_blocks。时间戳不一致的输入不会融合，需在上游提供扫描时刻位姿。窗口内的私有话题为 `/boundary_mapping/occupied`、`/boundary_mapping/free` 和 `/boundary_mapping/frontier`，均为 world 系 PointCloud2。前两项是局部实时分类，第三项为窗口内历史库六向前沿去重后的空闲格心。另有 `history_occupied`、`history_free` 和 `history_frontier` 三个历史话题，显示窗口向外各扩一块的范围。另可订阅 `weak_occupied` 观察正 log-odds 的未确认格，`global_occupied` 低频显示历史占据，`window` 是窗口、机头和轨迹的 MarkerArray。只在有订阅时生成调试点云，这些遍历与发布会增加帧耗时。远处历史由 `History::pending` 分页检索和 `candidates` 按块恢复。

以下核心测试与录包回归命令均从 `diff_core/src/Planner_ws` 执行。只验证核心时无需 ROS。

```bash
cmake -S src/boundary_mapping -B /tmp/boundary-core -DMAPPING_ROS=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/boundary-core -j3
(cd /tmp/boundary-core && ctest --output-on-failure)
python3 analysis/frontier_memory_check.py
```

## 8 月 4 日录包回归

在 Noetic 环境中，使用新的输出目录。命令参数依次为录包、输出目录、点云、里程计、三轴平移、切片高度。此录包用机体原点近似雷达原点，未获得独立标定证明。程序按时间戳精确匹配，有遗漏时会输出 unmatched 数量。回放默认读 world 坐标系。在线话题验证使用相同的零平移和 `odom:=/lidar_slam/odom`，在独立 ROS master 以 0.7 倍速播放，只向该 master 发布两个输入话题。

```bash
bag=../../../bags/2026-08-04-01-36-57.bag
out="$(mktemp -d)/run"
rosrun boundary_mapping mapping_replay "$bag" "$out" /cloud_registered /lidar_slam/odom 0 0 0 1.25
python3 analysis/inspect_replay.py "$out" --png "$out/preview.png"
```

也可直接使用附带的结果，验证脚本需要 Python 3 和 NumPy，生成 PNG 另需 matplotlib 和中文字体。

```bash
python3 analysis/inspect_replay.py results/aug04
```

[逐帧切片](results/aug04/slice.bin.gz) 按帧存储两个 uint8 平面，行沿 +X，列沿 +Y。第一平面低两位为持久三态，bit2 为当帧有效端点，bit3 为水平前沿。第二平面为 `round(254 × P_occ)`，255 表示高度在窗口外。图中高度为 [1.25, 1.50) m，橙色只显示该层水平前沿，计数则涵盖全图三维六向面。切片验证器在内存中重建这一小段回放，用独立解码与稠密邻域判断核对各帧和最终索引。

| 72 帧本机回放 | 结果 |
|---|---:|
| 时间戳匹配 | 72 / 72 |
| 输入射线 / 有效 hit | 2,676,956 / 2,475,235 |
| 格访问 / 计数写入 / 批内提交 | 48,096,312 / 5,150,853 / 197,187 |
| 局部分类跳变 / 历史实际变更次数 | 59,684 / 51,395 |
| 滑动次数 / 重载体素 | 12 / 271 |
| 全局已知 FREE / OCCUPIED | 36,587 / 7,050 |
| 有数据块 / 有前沿块 / 有向面 | 58 / 54 / 13,106 |
| 历史分类编码净载荷 / 数据库文件 | 19,479 B / 53,248 B |
| 单帧 integrate 中位数 / P95 | 18.57 / 38.59 ms |

耗时含同步写库和滑动，不含录包解析、可视化和话题发布，仅是本机这次运行，不代表机载实时性能。离线与 ROS 订阅回放逐块比对数据库的键、编码和前沿面数，最终一致。该包没有提供用于评估真值的逐格占据标签。历史编码只存分类，未实现多帧独立确认、动态物体追踪、历史年龄衰减和异步写盘。
