# State2State 滚动重规划闭环仿真

## 在 RViz 中试飞

使用独立的 ROS1 Noetic master 和带 OpenGL 的显示环境。[click_demo.launch](src/motion_planner/launch/click_demo.launch) 设置全局 `/use_sim_time=false`，同时启动森林渲染器、联合建图规划节点和 RViz。无需另启建图、控制器或旧的预览入口。以下路径使用开发容器的挂载位置。

```bash
cd /root/ws/diff_core
source /opt/ros/noetic/setup.bash
catkin_make -j3 --force-cmake -DCMAKE_BUILD_TYPE=Release -DMARSIM_ROOT=/root/ws/ripneon_ws/vendor/marsim_render
source devel/setup.bash
(cd build && ctest --output-on-failure)
roslaunch motion_planner click_demo.launch
```

1. 起点为 (0, 0, 2) m，进入 `WAIT_GOAL` 后选择 **2D Nav Goal**，在 world 的 (36, 0) m 附近按下、拖动并松开一次。点击话题为 `/planner/click`，高度由 `height_m:=2.0` 指定。姿态不参与规划。三维目标可向 `/move_base_simple/goal` 发送 world 系 PoseStamped，保留 z。
2. 红球是全程目标，橙球是当前局部停车点。灰线和青线分别表示搜索路径、简化引导线，蓝色线框为凸走廊，绿色是执行段，紫色是待切换段，金色是预留停车分支，橘红色是正在执行的制动段。白线与蓝色机体来自里程计。占据点随扫描更新。
3. 可以在飞行中重新点击换目标。到达后保留目标，等下一次任务。到达后重复点同一点也会创建新任务并重新计时驻留。飞行中相同目标会去重。新任务清空白色历史线，旧轨实际执行至接续时刻。另一个加载相同 ROS 环境的终端可查看状态或按需调用以下服务。

```bash
rostopic echo /planner/navigation
rosservice call /planner/pause "data: true"
rosservice call /planner/pause "data: false"
rosservice call /planner/cancel
# 仅在 FAULT 后，确认静止和当前位置安全再调用，成功后需重新发目标
rosservice call /planner/reset_fault
```

暂停保留目标，取消清除目标。两者均停止续接，沿仍通过复核的局部轨迹到静止末端，期间可能继续移动数米。请勿将其用作急停。

终端默认显示 `[FSM]` 状态变化与飞行中每秒摘要。`goal` 为任务代次，`last_solve` 为最近一次后台结果，`joins` 为累计普通接续数与运动中发起的作业数。上一轮求解成功不代表之后的新地图仍然通过复核。风险发生时，`blocked` 为命中，`unverified` 为证据不足，`clear_prefix` 为已证实前缀剩余秒数，`brake_in` 为距已预约停车接管的秒数。

- 等待起飞时分别报告 `start_area` 和 `goal_area`。发出远目标时，`CLEAR` 与 `OUTSIDE_WINDOW` 的组合允许继续接力。`EXPIRED` 表示按原始空闲证据曾可通行但当前已过期，`UNVERIFIED` 表示缺少完整证据，`BLOCKED` 表示包络有命中。
- 静止在一条种子边长以内且目标被占据时进入 `GOAL_BLOCKED`，不重复发起短轨。目标可通后自动重试，也可以直接换目标。即使已经在到达容差内，未证实的目标也不会报告到达。
- `FAULT` 会锁定执行，禁止用新点击自动解除。显式复位要求故障后新鲜的静止里程计和经地图确认的当前位置，清除旧目标与在途作业，保留故障计数。
- 在启动命令追加 `log_frame_stats:=true` 可恢复逐帧 Mapping 性能日志。单独启动 Mapping 仍默认开启。

## 规划与反馈

- **建图**　MARSIM 用独立的 [20 m 雷达配置](src/boundary_mapping/simulation/long_range_2.yaml) 生成同戳的 10 Hz 点云和里程计。Mapping 积分量程 20 m、盲区 0.2 m。给定水平保证半径 R 和分辨率 r，每轴取 2 ceil(R/(16r)) + 1 个块。默认 r = 0.25 m，11 × 11 × 3 块覆盖 44 × 44 × 12 m，水平单侧至少 20 m。垂直覆盖独立，遮挡、视场和机体包络会缩短实际可用距离。静态单层快照保留连续在窗内的有效原始时间，重算换入格、历史命中和本帧观测，证据有效期 8 s。仅静态森林 click_demo 默认启用 `hold_static_near_field`。对激光原点各轴盲区加一格内连续保有实测空闲的体素，暂停计算已在近场内经过的时间。入场前的证据年龄和未来使用时长仍计入有效期。新命中、换出、断帧或不再严格空闲均不能继承该状态。离开近场按原始时刻检查。可用 `hold_static_near_field:=false` 关闭。禁止在动态环境使用这项静态假设。
- **[三维搜索](src/motion_planner/src/frontend/search/local_route.cpp)**　15 m 是含复用弦长的局部折线路程上限。先试直连。对窗内可验证的终点使用 26 邻域 A*，优先级为累计弧长加欧氏距离，速度方向仅处理平局。远目标使用加权搜索选接力点，固定接力点后以剩余节点和至多四分之一剩余时间尝试同样的 A* 精修，未完成时保留原路线。没有足够进展时用剩余节点预算回到原始分辨率。每次搜索最多展开 4000 节点。若当前证据连终点包络都无法覆盖，按局部接力搜索，进展停滞时提前结束。两层均由 Mapping 在原地图检查完整机体扫掠。优先为半边长 0.20 m 的机体额外留 0.14 m 搜索余量，缺路时可仅移除额外余量。按巡航与加减速时间前瞻查询以排除即将过期的回程证据，最终按实际段末时刻复核。
- **[带时引导](src/motion_planner/src/planning/continuation.cpp)**　切换前继续执行原多项式。从切换时刻沿旧轨最多截取 7.5 m，过长时在真实曲线上二分截取。遇到明显折返、缺证或风险分离时间则截断。原凸域经整域重验后复用，失败时对该边重新生成。保留旧引导的物理时长和退出速度，新增段按转角及双向加减速传播估计初值。换目标或制动后只继承真实 PVAJ。
- **路线选择**　按引导长度减去目标距离缩短量，加上首端速度反向、转弯和未利用视距的代价。出现明显绕行或复用后未能接通窗内目标时，从同一 PVAJ 另搜一路，最多占剩余预算的一半。通常要改善一个格距才换路。新路线直接完成原本未接通的任务时，允许增加不到一个格距的等效代价。局部中继必须比切换点更接近目标，最小进展取到达容差和栅格边长的较小值。对已优化曲线再按同一切换时刻估算剩余弧长加末端到目标直线距离。候选多走超过两个种子边长（终段为一个）且旧轨仍安全、能覆盖下一轮接续时优先保留旧轨。该处采样只用于选路，安全性独立连续验证。`KEPT_ACTIVE` 表示此次作业选择保留旧轨。
- **[后端](src/motion_planner/src/planning/plan.cpp)**　七次 NUBS 使用 M−1 阶块追赶、最小能量解析梯度和局部代价的一次伴随反传。普通 L-BFGS 使用弱 Wolfe 线搜索和标量初始逆度量。[在线配置](src/motion_planner/config/navigation.yaml) 的巡航软限为 5.7 m/s，硬限分别为 6 m/s、10 m/s²、60 m/s³。运动罚重按各阶上限平方归一，额外约束引导偏差与相邻时长比。加入[平滑弧长积分](src/motion_planner/src/optimization/cost/arc_length.hpp)，每米权重等于时间权重除以巡航速度。每段按次数取七个求积小区间，速度偏导和时间偏导并入已有伴随回传。首轮失败可在同一时间预算内放弃旧引导重试，初始状态不变。主轨终点保持停车边界，整条曲线通过连续验证才允许提交。
- **[执行](src/motion_planner/src/runtime/navigation.cpp)**　控制周期 10 ms，普通重规划周期和前向接续均为 100 ms，预留两个控制周期供提交，单个后台作业预算 80 ms。规划时原参考持续执行。每次重试重取未来 PVAJ，提交前复核任务代次、父轨序号、时间和最新地图，切换时检查四阶状态各分量最大误差不超过 1e−7。安全终段通常停止重复求解。若新地图到来且剩余曲线比直线多出一条种子边长以上，允许从同一切换点重新搜索。仅接受仍直达目标、预计不晚到且剩余路程至少缩短一格的精修。仅向仿真器发布 `/planner/sim_reference`。到达需实际距离 ≤0.15 m 且速度 ≤0.10 m/s，按不同里程计时间戳连续驻留 0.5 s。

## CIRI 凸走廊

[分离平面](src/boundary_mapping/mapping/geometry/polytope.cpp) 与 [内接椭球](src/boundary_mapping/mapping/geometry/inscribed_ellipsoid.cpp) 位于 Mapping 几何层。参考 real_planner 的 CIRI 交替迭代流程，按当前地图的立方体机体、完整体素与证据时效独立实现。种子边长上限配置 2.5 m，外盒向外最多扩展 1.5 m。

先在完整搜索折线上用 Mapping 逐段检查机体直连，在保持原始折点次序的可见图上用动态规划选择弧长最短的折线，再等分为不超过种子边长的直线。这样 2.5 m 限制的是走廊种子的长度。

1. 将占据、近期命中、未知和过期格按机体半边长膨胀。用三个坐标轴和种子方向与它们的叉积寻找严格分离面，保证整条种子位于初始可行域。
2. 默认 `ciri_iterations: 2` 包括初始分离和一轮精化。内接椭球写为 c + L u，其中 L 为正对角下三角矩阵，u 为单位球内点。每个平面要求 n·c + ‖Lᵀn‖ < b。用九变量对数障碍牛顿法近似最大化 log det L。该小系统只用于几何构造。
3. 在椭球坐标下按距离排序，以有界坐标下降近似求最近体素点，再用整个立方体的支撑值切平面。若新面会切入椭球或侵蚀种子已有的公共球，保留原可行面。数值退化保留上轮解。相邻种子共享端点，保留其邻域，不承诺全局最大交叠。
4. 逐格重验整个凸域，后端将外盒和切面一起交给分层 Bernstein 凸包约束。末端使用独立的连续曲线扫掠，新地图重新验证。RViz 展示平面交线裁剪得到的真实棱边。
5. 合并复用段和新增段后，在非相邻凸域内缩四分之一格的所有平面与外盒上裁剪直弦。仅当公共区间有正长度且两边都满足边长上限才删去中间域。两条新边各自处在原认证凸域内。重算引导时长时只保留未变前缀，最终还需复核新轨的真实使用时间。此法不会消除所有几何冗余。

## 预测碰撞与停车

[预测器](src/motion_planner/src/execution/flight.cpp)用 de Casteljau 截取剩余曲线，按时间逐段调用 Mapping 连续扫掠。对首个无法放行的段，二分已验证前缀的终点，直到区间宽度不超过一个控制周期。占据和缺证都不能通过。时间区间是当前地图证明的边界，不能当作精确物理碰撞时间。

1. 若已排定候选仍通过当前地图复核，且旧轨安全前缀覆盖切换点，则按原计划执行接续。切换后被替换的旧尾段不再参与决策。
2. 主轨已验证可停。对剩余时域足够的候选，工作线程另外在前瞻时间、重规划周期与交接余量之和处预制分离分支，默认 0.22 s。预制失败时仍必须有完整可停主轨。预警后检查父轨序号、分离时刻和新地图，倒序尝试至多 21 个分离时刻，为重试争取时间。有效预制分支可作为下限。优先尝试沿旧轨的两段七次停车，其次试解析中间点与单段 Hermite 终点。搜索时长由速度、加速度、jerk 和证据预算派生。所有常规分支都不可行时，仅在当前切换点再试最多 12 个停车时长，每个时长沿三个轴正负方向各试两个偏移量，上限取一格和机体直径中的较小值。所有停车轨须独立通过 PVAJ、动力学与整段连续扫掠。
3. 有可行分支后锁定切换时刻。新地图重新检查主轨和停车段，原分支仍有效时不向后推迟。剩余时间足够时立即重规划，失败后同一快照等待 20 ms 再试，新地图可以提前唤醒。到点无有效替代方案才接管制动，即使没有下一帧地图也会触发。制动期间可从制动轨的未来状态重新接续。
4. 若新地图使所有可用延续均无法验证，则进入锁定的 `FAULT`，禁止用自动静止重启掩盖中断。地图输入超时 0.5 s 返回 `WAIT_INPUT`。仿真器丢失参考后只保持最后位置，未模拟真实飞行器断流动力学。

[状态消息](src/motion_planner/msg/NavigationStatus.msg)中，replans 为运动中发起的作业，replacements 为实际完成的普通接续，joins 还包括制动接管。forecasts 为进入风险状态的次数，reserves 为生成停车分支的次数，brakes 仅计真实接管。recoveries 仅计仍有风险时通过普通接续解除的次数。风险随地图变化消失时不会重复计入。revoked 为撤销计数，emergencies 单列无法验证安全延续的故障。

## 闭环复现

无屏环境仍需要 OpenGL。第一个终端可执行以下命令。

```bash
xvfb-run -a env LIBGL_ALWAYS_SOFTWARE=1 roslaunch motion_planner click_demo.launch rviz:=false
```

第二个终端加载相同 ROS 环境，每条命令使用全新仿真，依赖 NumPy、SciPy 和 rospy。长任务在同一张图中连续访问 (36, 0, 2)、(−18, −3, 2)、(36, −9, 2.3) m。

```bash
tests=src/Planner_ws/src/motion_planner/tests
python3 "$tests/click_forest.py" --cycles --goal 36 0 2
python3 "$tests/forest_mission.py" --long --cycles /tmp/flight.csv > /tmp/mission.json
python3 "$tests/forest_mission.py"
python3 "$tests/forest_mission.py" --repeat-click
python3 "$tests/forest_mission.py" --hover
```

[单次发点测试](src/motion_planner/tests/click_forest.py)验证直线受阻、距离超过量程、采用 A* 和接续、里程计到达并驻留。独立测试进程对里程计折线每隔至多 0.02 m 取样，计算到森林真值点的最小无穷范数距离并扣除 0.01 m 采样误差。该下界对应机体中心，须大于 0.20 m，不能证明传感器帧之间的连续实际运动或未采样表面也有相同间距。加 `--cycles` 可输出 [逐周期数据](src/motion_planner/msg/PlanningCycle.msg)，来自 `/planner/cycles`。

[停留后重新发点与局部选路复测](results/navigation/hover/README.md)记录本版统计。[剪枝与多任务闭环复测](results/navigation/shortcut/README.md)记录上一版统计。[15 m 长距离试飞与计时](results/navigation/ciri/README.md)记录前版 CIRI 实验。[历史低速多目标回归结果与耗时](results/navigation/rolling/README.md)包含复用对照、运动接续误差、预警与制动统计。[旧版记录](results/navigation/forest.json)保留供历史比较。本阶段只覆盖静态森林和理想平移执行器，局部搜索可能陷入需要全局回退的地形，制动离散搜索也不保证总能找到可行解。
