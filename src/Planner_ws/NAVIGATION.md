# State2State 单目标闭环仿真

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
2. 红球是全程目标，橙球是当前局部停车点。灰线和青线分别表示搜索路径、简化引导线，蓝色透明盒为走廊，绿色是执行段，紫色是待切换段，橘红色是停车轨迹。白线与蓝色机体来自里程计。占据点随扫描更新。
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
- **[前端](src/motion_planner/src/frontend/search/local_route.cpp)**　保留最终目标，先尝试局部直达，受阻时用三维 26 邻域加权 A* 搜索已知自由空间。默认局部路程 3.5 m，每次搜索至多展开 4000 个节点。Mapping 检查每条边的包围盒和机体包络。优先附加 0.08 m 余量，必要时回退到 0.20 m 机体半边长。简化路径后按六个面独立扩张，参考点走廊已经计入机体尺寸。
- **[后端](src/motion_planner/src/planning/plan.cpp)**　路径、转角和端速提供时间初值，逐段绑定走廊半空间，七次 NUBSTrajectory 与分层凸包优化联合调整内点和时长。默认 Jump，可用 `metric:=coupled_quarter`。每段计划末端速度、加速度和 jerk 归零。提交前按原始运动学约束、走廊与最新地图复核。
- **[接续与执行](src/motion_planner/src/execution/flight.cpp)**　控制周期 10 ms，后台每 0.35 s 尝试重规划，取旧轨未来 0.15 s 的位置、速度、加速度、jerk 作为新边界。任务代次、父轨序号、截止时间和切换时刻状态都必须匹配。新地图到来后裁剪已执行前缀，对剩余曲线调用 Mapping 的连续扫掠检查。通过 `/planner/sim_reference` 驱动理想平移执行器，朝向固定。最新实测位姿返回下一轮建图。
- **[状态机](src/motion_planner/src/runtime/navigation.cpp)**　从 `WAIT_INPUT`、`WAIT_GOAL` 进入 `PLANNING` 和 `EXECUTING`。候选失败时继续有效旧轨。旧轨失效先尝试接入经验证的短停车轨迹，进入 `STOPPING`。若无可验证轨迹则撤销参考，仿真器保持最后位置，等待静止反馈后在 `RECOVERY` 重试。暂停后静止进入 `PAUSED`。输入超过 0.5 s 未更新回到 `WAIT_INPUT`，时间倒退或求解异常进入 `FAULT`。局部停车不会结束远端任务。最终距离 ≤0.15 m 且速度 ≤0.10 m/s，按不同里程计时间戳持续至少 0.5 s，才从 `SETTLING` 进入 `ARRIVED`。

[配置](src/motion_planner/config/navigation.yaml)与[状态消息](src/motion_planner/msg/NavigationStatus.msg)中，generation 标识任务代次，sequence 累计已接管轨迹（含停车），joins 仅计连续接续，searches 计采用 A* 的已提交轨迹。rejected 计拒绝候选，brakes 计成功接入的短停车轨迹，revoked 计撤销执行参考或待执行任务。撤销后可能发生理想悬停，连续性统计不覆盖中断重启。

## 复现与结果

无屏环境仍需要 OpenGL。可在第一个终端执行以下命令。

```bash
xvfb-run -a env LIBGL_ALWAYS_SOFTWARE=1 roslaunch motion_planner click_demo.launch rviz:=false
```

第二个终端在工作空间根目录加载相同环境。每次使用全新仿真，只选一条执行，启动后不手动发点。测试依赖 NumPy、SciPy 和 rospy。最后一条对应的仿真追加 `metric:=coupled_quarter`。

```bash
python3 src/Planner_ws/src/motion_planner/tests/click_forest.py
python3 src/Planner_ws/src/motion_planner/tests/click_forest.py --goal 13 -5 2
python3 src/Planner_ws/src/motion_planner/tests/click_forest.py --goal 16 0 2.3 --spatial
python3 src/Planner_ws/src/motion_planner/tests/click_forest.py --goal 17 0 2
```

[单次发点测试](src/motion_planner/tests/click_forest.py)验证直线受阻、距离超过量程、实际采用 A* 和接续、反馈到达并驻留。下表为[四次独立记录](results/navigation/forest.json)，耗时从发送目标计至驻留确认，包含飞行时间。实际路径按里程计折线计。独立测试进程对该折线每隔至多 0.02 m 取样，计算到原始森林点的最小无穷范数距离并扣除 0.01 m 采样误差。该下界对应机体中心，需大于 0.20 m，无法证明传感器帧之间的真实连续运动或未采样物体表面也有相同间距。

| 目标 (m) | 度量 | 耗时 (s) | 路程 (m) | 距离下界 (m) | 接续 | 短停车 | 撤销 | 结果 |
|---|---|---:|---:|---:|---:|---:|---:|---|
| (14, 0, 2) | Jump | 10.82 | 16.41 | 0.422 | 24 | 4 | 0 | ARRIVED |
| (13, -5, 2) | Jump | 11.65 | 15.33 | 0.491 | 19 | 0 | 2 | ARRIVED |
| (16, 0, 2.3) | Jump | 12.25 | 17.63 | 0.431 | 26 | 3 | 0 | ARRIVED |
| (17, 0, 2) | coupled_quarter | 11.02 | 18.66 | 0.437 | 24 | 3 | 0 | ARRIVED |

[RViz 鼠标点击记录](results/navigation/rviz.txt)对应 (13.866, -0.180, 2) m，接续 28 次后到达。[任务控制记录](results/navigation/controls.txt)覆盖运动中换目标、暂停、恢复与取消。补充无效快照检查和停车接续失败保护后，Release 构建与工作空间 47 项 CTest 全部通过，[14 m 再测](results/navigation/recheck.json)在 9.82 s 到达，接续 20 次，撤销 0 次。实时渲染和异步求解会使路径与计数随运行变化。

本阶段只覆盖静态森林与理想执行器。斜向路线曾两次撤销参考并自行恢复，不能把整段飞行视为连续动力学仿真。有限视野搜索可能卡在需要大范围回退的凹形障碍中。当前没有全局拓扑脱困、动态障碍预测或真实飞控接管能力。
