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

1. 起点为 (0, 0, 2) m，进入 `WAIT_GOAL` 后选择 **2D Nav Goal**，在 world 的 (14, 0) m 附近按下、拖动并松开一次。点击话题为 `/planner/click`，高度由 `height_m:=2.0` 指定。姿态不参与规划。三维目标可向 `/move_base_simple/goal` 发送 world 系 PoseStamped，保留 z。
2. 红球是全程目标，橙球是当前局部停车点。灰线和青线分别表示搜索路径、简化引导线，蓝色透明盒为走廊，绿色是执行段，紫色是待切换段，金色是预留停车分支，橘红色是正在执行的制动段。白线与蓝色机体来自里程计。占据点随扫描更新。
3. 可以在飞行中重新点击换目标。到达后保留目标，等下一次任务。另一个加载相同 ROS 环境的终端可查看状态或按需调用以下服务。

```bash
rostopic echo /planner/navigation
rosservice call /planner/pause "data: true"
rosservice call /planner/pause "data: false"
rosservice call /planner/cancel
```

暂停保留目标，取消清除目标。两者均停止续接，沿仍通过复核的局部轨迹到静止末端，期间可能继续移动数米。请勿将其用作急停。

## 规划与反馈

- **建图**　MARSIM 随执行位置生成 10 Hz 同戳的 `/cloud_registered` 和 `/Odometry`。Mapping 负责融合并交付只读 MapSample，包括地图、位姿和世界系速度。规划器不读取森林 PCD。雷达量程 12 m、盲区 0.2 m、每米三格。仅此静态入口启用空闲证据沿连续地图版本保留，沿用原观测时间，新命中优先，窗口外证据丢弃。执行到每段结束都需满足 8 s 证据期限。

- **[前端](src/motion_planner/src/frontend/search/local_route.cpp)**　保留最终目标，已知自由空间内先试直达，受阻时用三维 26 邻域加权 A*。局部折线路程 4 m，每次搜索最多展开 4000 个节点。Mapping 逐边检查整盒，优先在 0.20 m 机体半边长外另留 0.14 m 搜索余量。可去除附加余量重试，始终保留实际机体包络。简化路径后沿盒的六个面独立扩张。
- **[带时引导](src/motion_planner/src/planning/continuation.cpp)**　接续时刻之前沿原多项式执行。之后从旧轨内部结点提取最多 2 m 引导，跳过不足两个前瞻时长的残段。按实际作用时间复核旧盒，必要时重新扩张，遇到缺证、分离边界或过长边即截断。扣除复用距离后从末端搜索，保留复用段的物理时长初值。换目标和制动后仅继承边界状态。设 `reuse_m: 0` 可做对照。
- **[后端](src/motion_planner/src/planning/plan.cpp)**　七次 NUBS 使用 M−1 阶块追赶、最小能量解析梯度和局部代价的一次伴随反传。普通 L-BFGS 使用弱 Wolfe 线搜索和标量初始逆度量。在线入口已移除 `metric` 参数，离线实验仍可用。联合调整内点与时长，软巡航上限 2.15 m/s，按原始 2.6 m/s、6 m/s² 和 25 m/s³ 硬限验收。初次失败后在同一预算内放弃旧引导和额外搜索余量再试一次，首端状态不变。
- **[执行](src/motion_planner/src/runtime/navigation.cpp)**　控制周期 10 ms，普通重规划周期和前向接续均为 100 ms，预留两个控制周期供提交，单个后台作业预算 80 ms。规划时原参考持续执行。每次重试重取未来 PVAJ，提交前复核任务代次、父轨序号、时间和最新地图，切换时检查四阶状态各分量最大误差不超过 1e−7。连接终点且安全时停止重复求解。仅向仿真器发布 `/planner/sim_reference`。到达需实际距离 ≤0.15 m 且速度 ≤0.10 m/s，按不同里程计时间戳连续驻留 0.5 s。

## 预测碰撞与停车

[预测器](src/motion_planner/src/execution/flight.cpp)用 de Casteljau 截取剩余曲线，按时间逐段调用 Mapping 连续扫掠。对首个无法放行的段，二分已验证前缀的终点，直到区间宽度不超过一个控制周期。占据和缺证都不能通过。时间区间是当前地图证明的边界，不能当作精确物理碰撞时间。

1. 若已排定候选仍通过当前地图复核，且旧轨安全前缀覆盖切换点，则按原计划执行接续。切换后被替换的旧尾段不再参与决策。
2. 其余情况从安全前缀末端扣除调度余量，倒序在至多 21 个候选时刻试算停车轨，包含当前时刻。对 0.3 至 1.8 s 每隔 0.1 s 尝试 Hermite 速度积分终点和旧轨半速投影终点。停车必须完整通过 PVAJ 硬限和机体实际扫掠复核。停车段内部使用地图边界作为求解定义域，不将整张地图视为安全走廊。
3. 有可行分支后锁定切换时刻。新地图重新检查主轨和停车段，原分支仍有效时不向后推迟。剩余时间足够时立即重规划，失败后同一快照等待 20 ms 再试，新地图可以提前唤醒。到点无有效替代方案才接管制动，即使没有下一帧地图也会触发。制动期间可从制动轨的未来状态重新接续。
4. 若新地图使所有可用延续均无法验证，则进入锁定的 `FAULT`，禁止用自动静止重启掩盖中断。地图输入超时 0.5 s 返回 `WAIT_INPUT`。仿真器丢失参考后只保持最后位置，未模拟真实飞行器断流动力学。

[状态消息](src/motion_planner/msg/NavigationStatus.msg)中，replans 为运动中发起的作业，replacements 为实际完成的普通接续，joins 还包括制动接管。forecasts 为进入风险状态的次数，reserves 为生成停车分支的次数，brakes 仅计真实接管。recoveries 仅计仍有风险时通过普通接续解除的次数。风险随地图变化消失时不会重复计入。revoked 为撤销计数，emergencies 单列无法验证安全延续的故障。

## 闭环复现

无屏环境仍需要 OpenGL。第一个终端可执行以下命令。

```bash
xvfb-run -a env LIBGL_ALWAYS_SOFTWARE=1 roslaunch motion_planner click_demo.launch rviz:=false
```

第二个终端在同一工作空间加载 ROS 环境。每条命令使用全新仿真，启动后不手动发点。依赖 NumPy、SciPy 和 rospy。最后一条命令在同一会话中依次完成四个目标。

```bash
tests=src/Planner_ws/src/motion_planner/tests
python3 "$tests/click_forest.py" --cycles --goal 14 0 2
python3 "$tests/click_forest.py" --cycles --goal 13 -5 2
python3 "$tests/click_forest.py" --cycles --goal 16 0 2.3 --spatial
python3 "$tests/click_forest.py" --cycles --goal 17 0 2
python3 "$tests/forest_mission.py"
```

[单次发点测试](src/motion_planner/tests/click_forest.py)验证直线受阻、距离超过量程、采用 A* 和接续、里程计到达并驻留。独立测试进程对里程计折线每隔至多 0.02 m 取样，计算到森林真值点的最小无穷范数距离并扣除 0.01 m 采样误差。该下界对应机体中心，须大于 0.20 m，不能证明传感器帧之间的连续实际运动或未采样表面也有相同间距。加 `--cycles` 可输出 [逐周期数据](src/motion_planner/msg/PlanningCycle.msg)，来自 `/planner/cycles`。

[多目标回归结果与耗时](results/navigation/rolling/README.md)包含复用对照、运动接续误差、预警与制动统计。[旧版记录](results/navigation/forest.json)保留供历史比较。本阶段只覆盖静态森林和理想平移执行器，局部搜索可能陷入需要全局回退的地形，制动离散搜索也不保证总能找到可行解。
