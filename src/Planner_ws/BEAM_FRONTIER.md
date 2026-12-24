# 从球坐标到多视点前沿评估

**零距离只提供一次带方向的测距尝试。** 可能是量程外、反射太弱或过近。它可以降低一个探索目标的优先级，绝不能据此把未知改成自由、降低占据概率或签发通行许可。

![三视点测试与同一批前沿的增益](results/beams/summary.png)

图上部统计全部方向。下部固定第 70 帧的 152 个 +X 面，对同一三维中心和法向追踪一帧，再投影到 YZ 平面。110 个休眠面中有 54 个几何边界消失，18 个仍处于边界但有了进展，38 个继续休眠。下图不计入新生成的面。[逐帧统计](results/beams/frames.csv) · [逐面数据](results/beams/faces.csv)

## 在 Noetic 容器里运行

在 `ros1_noetic` 内，从整个 diff_core 构建。仿真使用同级 `ripneon_ws/vendor/marsim_render` 及仓库中的 `forest.pcd`。需要 OpenGL 和可用的显示服务。无桌面时用下面的自动审计。

```bash
cd /root/ws/diff_core
source /opt/ros/noetic/setup.bash
catkin_make -j3 -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
roslaunch boundary_mapping beam_demo.launch
```

[专项实验](src/boundary_mapping/launch/beam_demo.launch) 自动跑完 80 帧，保持最后画面直至 Ctrl+C。RViz 在 Views 里双击 **Beam experiment** 可切到近景，自由旋转。Frontiers 组的蓝色是活跃面、紫色是休眠面，黄色为粗层占据。勾选 Observations 下的 Fine occupied 和 Clear votes 可观察细层和有效穿越。要手动飞森林，停止专项实验后另起以下命令。手动模式没有合成测试板或脚本位移。

```bash
roslaunch boundary_mapping forest_live.launch beam_observation:=true fine_grid:=true
```

默认 10 Hz。控制面板内按 W/S、A/D、R/F 平移，Q/E 旋转。想累计独立视点，应横移并持续覆盖同一处前沿，单纯转动机身不增加基线。

### 一键录制和审计

```bash
cd /root/ws/diff_core
source /opt/ros/noetic/setup.bash
source devel/setup.bash
run_dir=$(mktemp -d)/beams
xvfb-run -a python3 -B src/Planner_ws/analysis/run_beam_demo.py "$run_dir"
echo "$run_dir/report"
```

[录制脚本](analysis/run_beam_demo.py) 自建本机 ROS master，启动 rosbag 和无 RViz 的专项场景，自动结束并等待写盘。目录必须是新路径。保留 `scans.bag`、`map.sqlite` 和日志。可单独用 [beam_audit.py](analysis/beam_audit.py) 复核已有实验，在装有 NumPy、Matplotlib 和 Noto Sans CJK 字体的环境下用 [plot_beams.py](analysis/plot_beams.py) 从 CSV 重绘图。

```bash
python3 -B src/Planner_ws/analysis/beam_audit.py "$run_dir" "$run_dir/recheck"
python3 -B src/Planner_ws/analysis/plot_beams.py "$run_dir/report"
```

## 验证范围和结果

[仿真适配](src/boundary_mapping/simulation/forest_live.cpp) 开启 MARSIM 的 `inf_point_en`，取渲染器实际输出的方向。12 m 量程下，24 m 未命中标记仅用于恢复方向，送给 mapping 的 XYZ 中删除这些点。没有从点云空洞推测射线。专项实验使用 MID-360 扫描图案和森林上空的空旷视野，将渲染原点沿 Z 抬高 24 m 后把结果平移回测试坐标系。[测试板和视点脚本](src/boundary_mapping/simulation/beam_scene.hpp) 在这些方向上叠加首次相交与回波丢失。下表从 1 开始编号。

|帧|场景|实测结果|
|---|---|---|
|1–4|合成俯视地板回波，建立有限的已知自由空间|首帧作为基准，第二帧起输出评价|
|5–10|−X 侧 x = −1.875 m 的板正常反射|第 10 帧粗层占据 24 格，细层 96 格|
|11–30|板完全失去测距并挡住背景，y = 0 m|无休眠面|
|31–50|y = +1.5 m|仍无休眠面|
|51–70|y = −1.5 m|第 51 帧休眠 121 面，第 56 帧达到 198 面，第 70 帧仍为 198 面|
|71–80|回到 y = 0 m，+X 侧 x = 4.375 m 出现有效背景，−X 板仍不反射|首帧 619 个有效回波，124 个面取得正增益，其中 76 个来自旧休眠面。最终累计 84 个旧休眠面取得正增益并退出休眠，剩余 114 个|

- 第 11–70 帧共计 601,946 束零测距。有效 XYZ、清除票、正增益均为零。第 11–80 帧逐帧对照第 10 帧，板上的粗细两层占据格**坐标集合**均完全一致。
- 第 70 帧有 1,284 个有向面，其中 1,027 个活跃、59 个需要换视点、198 个休眠。休眠占 15.4%。这衡量的是候选变化，不能直接换算成飞行时间或路径长度节省。
- 对同一包只读 XYZ 和里程计，执行 `mapping_replay --beam-demo --hierarchical --ray-updates=block` 对照。80 帧匹配，零漏配。回放中用独立稠密参考逐帧检查粗细层观测与 log-odds、历史分类和有向面，零错误。实时有旁路与离线无旁路的最终 SQLite `blocks` 表中 6 条记录逐字段一致。实时节点没有逐帧导出所有 log-odds。
- 普通森林开启旁路的悬停试跑记录了 76 帧 XYZ、76 帧球坐标和 75 帧评估。原有两组 61 帧森林往返回归也分别通过。它们与专项实验使用不同轨迹。

**结论的适用范围**　本试验是人为丢弃一个已有障碍物的测距，未做光学反射率建模。位姿由仿真器提供，离散换位，每帧内部无运动。它验证无回波本身不会清除旧障碍，不能证明从未回波的物体能被检出，也未覆盖背景穿透、误匹配、定位漂移或其他有效射线导致的错误清除。真机若整帧没有可配准点，FAST-LIO 可能不给出有效位姿或点云，此时评估停止累计。

## 数据链与判据

### 驱动与定位

默认仍由 `MID360_config.json` 选择笛卡尔模式，mapping 的 `beam_observation` 默认关闭。显式开启球坐标模式后，驱动在同一批原始包上分流。

1. [定位路径](../Localization_ws/src/livox_ros_driver2/src/comm/spherical.h) 用毫米深度、百分之一度天顶角 θ 和方位角 φ 还原米制坐标。方向为 `(sin θ cos φ, sin θ sin φ, cos θ)`。按原顺序保留线号、强度、标签和相对时间，零距离保留零向量时隙。现有 `/livox/lidar` 仍为 CustomMsg，FAST-LIO 原有盲区过滤继续生效。未修改 FAST-LIO 源码。
2. [旁路](../Localization_ws/src/livox_ros_driver2/src/io/beam_frame.h) 在定位点转换后接管原始包。定位回调完成后投递到容量 4 的单生产者单消费者队列。满时舍弃观测批，不等待订阅者。驱动主线程组装 `/livox/beams`，保留零距离的方向、首包时间、逐点偏移、设备和批次元数据。对单雷达运行，检测到混合设备或损坏包则拒绝。包序检查只覆盖批内可见的跳号，无法证明每个激光脉冲都已接收。
3. [建图接入](src/boundary_mapping/io/ros1/beam_monitor.cpp) 等待 `/cloud_registered` 与 `/Odometry` 严格同戳。原有分层 DDA 和概率融合结束后，主线程复制当前窗已知段和命中风险，无需等待方向观测。工作线程保留至多 6 个地图时刻做关联。末束与最近地图版本差不超过 5 ms，按各束采样时刻线性插值平移、SLERP 插值姿态，再应用雷达到 IMU 外参。禁止外推，拒绝超过 200 ms 的位姿间隔、缺包标记和异常时序。拒绝只影响评估。快照复制有额外开销，分流也会增加驱动解码和 ROS 带宽。

### 可见性、覆盖和收益

[角度索引](src/boundary_mapping/mapping/observation_manager/angular/coverage.cpp) 以 0.5° 为桶，保留桶内全部样本。先按面外接球和帧内平移扩展角度范围，再按每束实际原点求交。仅接受从自由侧入射、法向余弦至少 0.25、在可信距离内的交点。每个面分成 2×2 子面，分别维护四种掩码。

|输入|对前沿的解释|
|---|---|
|没有射线交到子面|未采样，不累计|
|零距离且标签通过，前方已知自由|只累计尝试覆盖|
|有效近处物体或只读 DDA 遇到占据、较早未知、当前命中风险|遮挡，不能据此休眠|
|盲区内回波或不可信标签|拒绝，不能据此休眠。当前保守筛选要求 tag 低六位全零，需结合实机记录核验|
|面附近或更远有有效回波|撤销低收益累计，由正常建图决定空间分类|

同一子面的通畅和遮挡证据可以同时存在，遮挡优先。只读 DDA 截止于目标面，不产生穿越票。保留默认 `observation_frames=4` 才有本帧命中风险数据，设为零会失去这项额外保护。

[评估器](src/boundary_mapping/mapping/frontier_manager/evaluation/assessment.cpp) 用世界粗栅格编号和六向法向标识一个面。面中心为 c，本次雷达位置为 o，方向 d = (c − o) / ‖c − o‖。相对任一已有视点 i，需同时满足夹角至少 15° 和横向基线 ‖(o − oᵢ) × d‖ 至少 0.75 m。相近位置重复扫描只合并掩码。

对更新前存在的面，沿法向取连续最多 4 个旧未知格，限定在两个窗口的交集及任务范围内。令这组格为 U，实测增益为

```text
G = 本次从 U 变为 Free 或 Occupied 的格数 / |U|
```

空集合收益为零。该指标衡量局部已知体积的增加，未估算后验熵，也不把变化因果归属到某一束。多个面可能共用目标格，不能把各面 G 相加当成全局体积。默认最多四格，正增益至少 0.25，超过低收益阈值 0.05。因此默认只有零收益能累积休眠证据。

[策略参数](src/boundary_mapping/config/frontier_policy.yaml) 默认要求 3 个独立视点，每个视点覆盖 4/4 子面，且至少 75% 子面得到两次以上视点支持。完整覆盖下后一条件自动满足，降低单视点门限时才有额外约束。回波、风险、遮挡或增益超过阈值均重置记录。几何面消失则标记已解决。新面先按活跃或范围外发布。[全局分块前沿历史](FRONTIER_HISTORY.md)按自由侧世界块持久化视点、掩码和休眠状态，每面至多 8 个视点。默认驻留预算为 32,768 面，滑出或超出预算的记录可以从同一历史文件按需恢复。使用默认临时文件名启动新任务时不会自动接续上次实验。

## 实机接入和规划接口

先核对 [球坐标配置](../Localization_ws/src/livox_ros_driver2/config/MID360_spherical.json) 的 IP 和设备能力。驱动外参保持单位变换。核验实际 FAST-LIO 生效的外参和时钟，当前 [mid360.yaml](../Localization_ws/src/FAST_LIO/config/mid360.yaml) 使用 `/mavros/imu/data`。三个终端分别加载同一 Noetic 工作区后运行。

```bash
roslaunch livox_ros_driver2 msg_MID360.launch spherical:=true
roslaunch fast_lio mapping_mid360.launch
roslaunch boundary_mapping mapping.launch database:="$(mktemp -d)/map.sqlite" map_id:=mid360_test beam_observation:=true fine_grid:=true
```

默认只接受时钟标记为 PTP 同步的真机批次。显式设置 `allow_host_beam_time:=true` 可诊断主机时间模式，不能消除收包抖动。若启用了其他标定文件，要同步调整 `lidar_rotation` 和 `lidar_translation`。尚未实测 MID-360 真机球坐标数据，需核验零距离是否保留真实角度、标签分布、末束时间残差和同轨迹定位误差。现有单测只验证构造包在两个驱动分派路径下的样例等价，无法保证切换雷达输出模式后的真实点云精度或 FAST-LIO 轨迹完全一致。

三个 PointCloud2 话题均在 `/boundary_mapping/` 下。原有 `frontier` 和 `history_frontier` 仍提供几何前沿。

|话题|含义|
|---|---|
|`frontier_active`|仅状态 0 的面中心，供常规候选筛选|
|`frontier_dormant`|仅状态 2 的面中心，保留几何边界|
|`frontier_assessment`|当前评价及消失面，含 x/y/z、direction、status、views、coverage、gain、no_return_mask，全部字段为 float32|

direction 按 −X、+X、−Y、+Y、−Z、+Z 编为 0–5。status 按活跃、需换视点、休眠、已解决、任务范围外编为 0–4。views 是满足覆盖要求的独立视点数，coverage 是至少两个视点支持的子面比例，no_return_mask 是本批次四位覆盖码。下游应核对时间戳，评估过期或未发布时回退到几何前沿。选择非休眠目标时仍要检查占据、未知、距离与可达性。可在 YAML 同时指定 `task_min_cell` 和 `task_max_cell` 限制粗格半开任务域。当前提供逐面候选和评估，尚未接入全局路径调度器，不能保证无界任务自动终止。
