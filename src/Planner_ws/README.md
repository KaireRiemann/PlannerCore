# Planner_ws · 三维规划与建图

沿用 diff_core 根目录的 ROS1 Noetic 工作空间。建图包名保持为 `boundary_mapping`，独立建图、可视化、录包回放和预测器的启动方式见[建图说明](MAPPING.md)与[预测器说明](../Perdictor_ws/README.md)。

从已有构建目录迁移时，在 Noetic 容器的 /root/ws/diff_core 下重新配置渲染器路径，避免 CMake 缓存指向旧目录。

```bash
source /opt/ros/noetic/setup.bash
catkin_make -j4 --force-cmake -DCMAKE_BUILD_TYPE=Release -DMARSIM_ROOT=/root/ws/ripneon_ws/vendor/marsim_render
source devel/setup.bash
(cd build && ctest --output-on-failure)
```

[森林仿真](FOREST_MAPPING.md)使用的本地录包位于 `src/Planner_ws/runs/forest`。该目录不纳入版本控制。渲染器为可选依赖，缺少时仍可构建建图与录包回放。

## State2State 闭环仿真

执行 `roslaunch motion_planner click_demo.launch`，等到 `WAIT_GOAL` 后用 RViz 的 **2D Nav Goal** 点击 (36, 0) m。系统保留远端目标，边飞边建图、绕障并接续局部轨迹，到达后自动悬停。启动依赖、状态机和单次发点测试见[闭环导航说明](NAVIGATION.md)。

## 自主探索设计

[探索闭环方案](EXPLORATION.md)对照 FUEL、RACER、EPIC 和 FALCON，说明如何从[全局前沿历史](FRONTIER_HISTORY.md)生成区域路线和观测视点，如何接入在线轨迹复核、回访和任务收尾。建议先看[森林起点与连通性回放](results/exploration/README.md)。联合节点提供手动目标预览，森林仿真还可以自动加载首个示例目标。

## 离线轨迹优化

[森林联合优化第五阶段](FIELD_STAGE5.md)比较增量全局图与联合场、20 mm 物理余量、动力学引导和非零 PVAJ 滚动接管，附固定种子、重搜修复与冻结地图的配对实验。

[森林联合优化第四阶段](FIELD_STAGE4.md)用 65 个长距任务与 125 条局部引导，比较多种子联合建场、通道代表、时空精修和自适应分段，并实测 CIRI 交叠对内点的限制。

[森林联合优化第三阶段](FIELD_STAGE3.md)拆分原生场与 CIRI 入口，比较多区域曲率、Woodbury、信赖域、增量建场和跨帧复证，讨论多通道规划与探索。

[森林联合优化第二阶段](FIELD_STAGE2.md)比较分层与延迟认证、可迁移证书、NUBS 时空耦合与解析场曲率，并对照 CIRI 导入和原生 DiffCorridorX 生成。

[森林 NUBS 走廊解绑基准](FIELD_BENCHMARK.md)在冻结的 CIRI 走廊上比较分层绑定、积分绑定、全局场解绑与减段，附逐轮结果和独立复现命令。

[离线后端、回放命令及原版对照](BACKEND.md)覆盖五次与七次 NUBS 的内点、时长联合优化，提供稠密积分、全量 Bézier 和分层凸包模式。独立入口为 `planner_replay_5` 和 `planner_replay_7`。物理约束复核、地图复核与求解器退出状态分别报告。[当前时间初始化与尺度对照](GUIDE_TIMING.md)说明如何选择带时引导、几何折线及热启动。[第一阶段收敛测试](CONVERGENCE.md)比较旧版、原生 FastLbfgs 和新版首次满足同等质量所需的工作量。

[空间能量 Hessian 与 L-BFGS 实测](CURVATURE.md)给出跳跃法、Gram 法、数值回退和同质量对照。离线回放保留标量默认值，追加 `guide jump` 或 `guide gram` 可启用空间预条件。

[时空能量 Hessian 与两次 Jump 回代](COUPLING.md)给出 U、K 的局部解析微分、完整 Hessian 向量积、短段压力测试和同质量计时。离线追加 `guide coupled_quarter` 可复现森林仿真使用的缓存 1/4 耦合模式。

## 森林仿真和 RViz

本节是静态轨迹预览。在独立 ROS master 和已加载 devel 环境的 Noetic 容器里启动[联合森林仿真](src/motion_planner/launch/planner_forest.launch)。此入口会设置全局 /use_sim_time，已有实机环境请另用单独的 master。

```bash
roslaunch motion_planner planner_forest.launch
```

默认需要编译 MARSIM 渲染器及可用的 OpenGL 显示。容器无物理屏幕时可用 `xvfb-run -a env LIBGL_ALWAYS_SOFTWARE=1 roslaunch motion_planner planner_forest.launch rviz:=false`。不具备渲染器时，使用已有的 lidar2 录包，命令为 `roslaunch motion_planner planner_forest.launch replay:=true`。录包约 6 秒，以半速单次播放，停止后因输入过期清空预览。重播请重启联合入口，避免时间倒退。

- 启动后由 Mapping 单独接收同戳点云和里程计。实时模式默认起点 (0, 0, 2) m、示例目标 (2.4, 1, 2) m。录包为运动中的预设路线，目标 (2.2, 0, 2) m。可用 `auto_goal:=false` 关闭一次性目标。RViz 的 **2D Nav Goal** 发到 /planner/click，按 `height_m:=2.0` 补高。原 /move_base_simple/goal 接受三维目标，保留 z。实时仿真可用 `control:=true` 打开原手动控制器。
- 默认用 GENERAL_360、0.2 m 盲区、12 m 量程、零外参。录包保留 0.25 m 网格，实时仿真默认每米三格。原 0.25 m 网格悬停时，0.20 m 机体半边长加 0.05 m 走廊余量正好接触下层证据不足的体素，见[起点检查](results/exploration/README.md)。用 `resolution:=0.25` 可以复现缺证行为。更粗的仿真网格可能合并狭窄通道，不能据此调整实机安全参数。
- [静态仿真策略](src/motion_planner/src/simulation/forest_preview.cpp)先检查分段直连，再尝试有限的水平单转折绕行。由 MapView 逐边确认走廊盒，分配折线时间，运行七次 NUBS 和分层凸包优化。仿真默认 `metric:=coupled_quarter`，可换 `scalar`、`jump`、`coupled`、`coupled_cached` 等离线同名策略。运动学和连续扫掠都通过才显示曲线。冻结地图的证据须覆盖最晚预览切换时刻和候选全时域，[六秒证据寿命](src/motion_planner/config/forest_preview.yaml)仅适合静态实验。
- [RViz 配置](src/motion_planner/launch/planner_forest.rviz)显示黄色占据点、蓝色机体、红色目标、浅蓝色参考点走廊、引导与绿色样条。白点按候选时间分配循环演示进度，不代表飞行器位置。/planner/guide 和 /planner/preview 为 Path，/planner/scene 为 MarkerArray。每个新版本检查期间清除旧候选，可能出现短暂空白。/planner/status 的 has_trajectory、pieces、duration_s、iterations、evaluations 和 factorizations 用于确认当前版本确实调用了优化器。
- 这是静止到静止的假设性候选。没有使用缺失的速度作为实测状态，没有执行服务器、自动跟踪、全局 A*、动态障碍或制动接管。目标换代和地图版本失配会使旧结果失效。用 `rostest motion_planner trajectory_preview.test` 在合成输入上复核多段样条、时间戳、暂停、撤销、障碍更新及超时。

## 联合运行

普通入口沿用机体到目标的静态直线及余量盒检查。`planner.launch` 和 `planner_forest.launch` 均只输出预览，不发布飞控指令。

在定位使用的 ROS master 上，从上面已加载环境的终端执行

```bash
roslaunch motion_planner planner.launch
```

默认使用内存数据库。持久化时追加 `database:="$PWD/mission.sqlite" map_id:=mission01`，不同世界坐标版本使用各自的数据库和标识。联合入口复用 [mapping.launch](src/boundary_mapping/launch/mapping.launch) 的节点名和私有话题，进程为 `planner_node`，ROS 节点名为 `/boundary_mapping`。同一命名空间内只启动联合或独立模式之一，避免重复写入。原有 forest_live.launch 自带建图节点，不能与联合入口直接叠加。

| 接口 | 类型与约定 |
|---|---|
| /cloud_registered、/Odometry | 地图侧唯一订阅点。同戳 world 系注册点云和机体位姿。仅使用位姿，不把默认 twist 作为速度 |
| /move_base_simple/goal | geometry_msgs/PoseStamped，`goal:=` 可重映射。目标需与地图同系，原样保留 z。首帧前或坐标无效时拒绝 |
| /planner/status | [PlannerStatus](src/motion_planner/msg/PlannerStatus.msg)，含任务世代、地图标识与版本、扫描和报告时刻 |
| /planner/preview | nav_msgs/Path，PREVIEW 时直线模式有两点，仿真模式为带时间戳的曲线采样。其余状态清空预览 |
| /planner/pause | std_srvs/SetBool，true 暂停，false 恢复并重新检查 |
| /planner/cancel | std_srvs/Trigger，撤销目标并使旧检查结果失效 |

收到有效扫描后，可在另一个已加载环境的终端发送与当前场景匹配的三维目标。以下坐标仅示范消息格式。

```bash
rostopic pub -1 /move_base_simple/goal geometry_msgs/PoseStamped \
  "{header: {frame_id: world}, pose: {position: {x: 4.5, y: 0.5, z: 0.5}, orientation: {w: 1}}}"
rostopic echo -n 1 /planner/status
rosservice call /planner/pause true
rosservice call /planner/pause false
rosservice call /planner/cancel
```

### 状态与调度

- 地图主线程严格配对同戳输入，完成融合和历史提交后，在写线程冻结 [MapSample](src/boundary_mapping/include/boundary_mapping/map_sample.hpp)。独立建图不创建规划副本。零时间戳、重复和倒退扫描不进入联合视图，坐标系重置或录包倒放后应重启并选择对应地图。
- [监督器](src/motion_planner/src/runtime/supervisor.cpp)通过独立的单线程 ROS 回调队列处理目标、暂停、取消和看门狗。首帧前、输入超期或采样时间晚于 ROS 当前时刻进入 WAIT_INPUT。收到有效输入后，无目标进入 IDLE，暂停时进入 PAUSED。
- 每次最多运行一个后台作业，作业的 [PlanningContext](src/motion_planner/src/model/planning_context.hpp) 固定地图、目标和配置。CHECKING 期间可换目标，新地图使旧预览失效，过时作业自然结束后被丢弃。只有任务世代和快照身份均未改变时才采纳结果。工作线程异常进入锁存 FAULT，需重启。
- 普通入口的 PREVIEW 表示直线及扩展盒均有足够的静态证据。BLOCKED 表示直线接触已知风险。UNVERIFIED 表示证据不足、越界或无法验证整盒。后两者都不能据此推断全局无路。

### 地图接口

[MapView](src/boundary_mapping/include/boundary_mapping/map_view.hpp) 在每个读版本内提供位置量化、格心、时效分类、线段、闭盒、单段五次或七次 Bernstein 曲线和折线余量盒查询。所有查询只读取副本。静态判碰使用与世界轴对齐的机体外包立方体。与障碍接触算阻挡，未知或窗外不放行。曲线使用控制点包围盒与有预算的中点细分，控制点越界本身不能证明碰撞。走廊当前只验证每条边的扩展盒，未做最大体积扩张。

[默认配置](src/motion_planner/config/preview.yaml) 仅用于预览。修改时将独立 YAML 通过 `config:=` 传入。监督周期需小于地图超时，证据时限需覆盖地图超时。预览查询用扫描时刻加地图超时作为证据需覆盖的最晚时刻，同时检查 ROS 数据年龄与单调接收时钟。证据只统计仍保留在观测环内且连续在窗的帧，先达到的限制生效。联合模式要求 `observation_frames` 为 1 至 8。细层打开时还要求八个子格均有足够证据。

雷达盲区、缺少近期合格穿越、仅靠历史恢复的空闲格都可能导致 UNVERIFIED。静止起点附近未被观测时尤其常见。当前没有自动清空机体周围体素的逻辑。请勿为获得预览而随意缩小真实盲区或机体外形。

### 回归

```bash
# 在 diff_core 根目录的 Noetic 环境执行
rostest motion_planner runtime.test
rostest trajectory_predictor forest.test \
  bag:="$PWD/src/Planner_ws/runs/forest/lidar3/forest.bag" \
  report:="$(mktemp -d)/forest.json"
```

第一项采用受控合成输入，检查单写订阅、目标、暂停恢复、撤销、障碍更新和地图超时。第二项额外依赖本地森林录包。纯地图核心的无 ROS 构建及更多实验见[建图说明](MAPPING.md)。
