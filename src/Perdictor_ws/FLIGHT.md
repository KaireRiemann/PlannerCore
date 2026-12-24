# 移动雷达下的动态目标检测与预测

本文记录上一版移动前端。当前 mobile.launch 默认启用[时序分类和遮挡恢复](RECOVERY.md)，复现本页方案请加 `learned:=false`。

[144 秒回放](src/trajectory_predictor/results/flight/flight.mp4) · [完整指标](src/trajectory_predictor/results/flight/benchmark.json) · [设备与扰动](src/trajectory_predictor/results/flight/stress.json) · [四份用于回放的逐帧记录](src/trajectory_predictor/results/flight) · [启动入口](src/trajectory_predictor/launch/mobile.launch)

主种子下，移动前端在开阔场找到了有回波目标的 98.4%，在森林找到了 39.4%。森林中 47.0% 的目标时刻没有回波，另有 32.1% 有回波但未匹配。密林仍有严重漏检，不能把没有输出解释成可以通行。

![同帧对比](src/trajectory_predictor/results/flight/benchmark.png)

## 一帧数据怎么走

![网络和处理流程](src/trajectory_predictor/results/flight/architecture.png)

### 1　自运动补偿与时序可见性

[ROS 适配](src/trajectory_predictor/scripts/cloud_tracker.py) 只订阅点云和里程计。TimeSynchronizer 队列各 4 帧，按 header.stamp 精确同步。坐标单位米，点云为小端 float32 XYZ。实际传感器应先处理帧内扫描畸变，提供采样时刻的雷达光心和姿态，机体里程计需先应用机体到雷达的外参。缺配对不更新，异常拒绝发布，正常空扫描发布空数组。

- 本地点云显式指定 sensor_frame，并核验里程计 child_frame_id。每个端点用同一帧的旋转和平移变换到世界系，p_W = R_WL(t) p_L + o_W(t)。默认输入已配准的 /cloud_registered，直接使用世界坐标。前端不估计里程计，也不在点级插值姿态。
- [短期表面记忆](src/trajectory_predictor/src/perdictor/frontend/endpoints.py) 只记录当前未选作前景的端点及 26 邻格的有效截止时间，分辨率 6 cm，寿命 3 s。候选半径 10 m，窗口额外保留 2 m，减少离开后返回时的重复起跟。移动时清空刚进入窗口的地址。403³ 个 int64 槽约 499 MiB，另有约 15.5 MiB 深度图，尚未计入模型、临时张量和运行库。此层无空闲穿越、静态概率或地图读写。
- [可见性](src/trajectory_predictor/src/perdictor/frontend/visibility.py) 将同帧方向向量按世界轴的方位角和仰角量化为 520 × 260 全景图。GPU scatter_reduce 取最近深度，横向周期延拓后做 3 × 3 最小池化。每个历史图有自己的光心。当前世界系端点 p 重投影到历史 i 时，用 p − o_i 计算像素和距离。两端均采用世界轴，历史坐标系无需再次旋转。只在历史邻域有回波且历史深度大于该距离加 0.35 m 时计一票。历史更近说明可能被挡，无覆盖、同面、过期均不支持前景。最多回看 30 帧、3 s，至少 3 票。每帧最多一票，连续悬停的同一视点也可投票。当前深度图在判断完成后才写入。
- 这一思路参考 [M-detector 的遮挡判据](https://github.com/hku-mars/M-detector) 和 [LiDAR-MOS 对连续扫描的利用](https://github.com/PRBonn/LiDAR-MOS)。这里使用自写的深度投票与短期端点记忆，没有加载两者的模型或源码。仿真按激光束计算最近交点，检测节点不遍历射线、不订阅建图结果。

### 2　点簇、几何中心和跟踪

[检测协调](src/trajectory_predictor/src/perdictor/frontend/detector.py) 先剔除稳定表面。已确认轨迹按当前采样时间外推，允许在预测中心 0.55 m 内补入未标为背景的本帧端点。已知静态表面仍然拒绝。新目标不依赖预测器返回值。

[聚类](src/trajectory_predictor/src/perdictor/frontend/surface.py) 在 CPU 上将 Z 距离缩放到 0.25 倍，按 7.5 cm 细格压缩，以 0.65 m 邻接距离求连通分量，回查原始点。超出 1.6 × 1.6 × 2.5 m 包围范围的簇丢弃。[几何拟合](src/trajectory_predictor/src/perdictor/frontend/geometry.py) 在所选设备上批量解中心化球面和水平圆方程，至少 6 点，拟合 RMS 门限 1.2 cm。退化时用可见范围中点和单侧厚度先验 0.35 m。几何体类别和尺寸没有输入检测器。

[关联](src/trajectory_predictor/src/perdictor/frontend/tracks.py) 使用六维位置速度卡尔曼滤波和两轮匈牙利匹配。距上次位置和当前先验的距离都须小于等于 0.35 + 4 Δt 米。4 点及以上可起跟，2–3 点只续跟。没有已确认先验支撑时，簇的点数要达到中心 0.65 m 内全部回波数的 25%。短窗融合当前簇和最多 3 个历史实测簇，按估计水平平移对齐，补足部分可见面。球面中心直接使用，圆柱保留水平拟合结果。

完整模式中，多次关联的中心创新须在 0.65 m 以内才能累计一致支持，达到 7 点可确认。单帧至少 14 点可直接确认。确认后允许短暂停顿。这个判据检查运动可达性，不要求速度显著非零，不能证明每个新出现的物体一定在运动。静止新增物、枝叶、点簇合并、位姿误差都可能造成误报。超过 0.8 s 未匹配回收 ID，扫描间隔超过 1 s 重置前端。每次只在当前实测支持下发 /cloud_tracker/targets，包含 ID 和世界系滤波中心。

### 3　物理基线、残差网络和自适应门控

[预测流](src/trajectory_predictor/src/perdictor/runtime/stream.py) 沿 ID 对齐最近 8 个扫描槽，10 Hz 时跨 0.7 s。空洞保留时间和掩码，不用外推填补。历史观测间隔超过 0.5 s 截断。对一个批次的 B 个目标并行计算，各目标独立。输入只有时序中心坐标、时间和有效位，未加入原始点云、类别、地图或相邻目标。

[模型](src/trajectory_predictor/src/perdictor/core/model.py) 以最近中心为锚点，按实际相对秒数在有效样本上最小二乘拟合带截距的三轴直线。匀速基线为锚点 + 拟合截距 + 速度 × 未来时差。预测速度单独由历史拟合，与跟踪器的滤波速度用途不同。

| 模块 | 数据形状或算子 | 可训练参数数 |
|---|---|---:|
| 历史编码 | B × 8 × 11，含相对 XYZ、三轴拟合偏差、三轴速度、时差、掩码 | 0 |
| 单层 GRU | 输入 11，隐藏 48，取末隐藏状态 | 8,784 |
| 残差头 | Linear 48 → 36，重排为 B × 12 × 3 | 1,764 |
| 门控 | Linear 31 → 24，SiLU，Linear 24 → 12，Sigmoid | 1,068 |
| 融合 | B × 12 × 3，每步 XYZ 共享一个门值 | 合计 11,616 |

门控输入为 8 个拟合偏差范数、8 个有效位、速度模、12 个残差范数、二次偏移一致性和有效时间跨度。每一步输出 p̂_k = p_CV,k + α_k Δp_k。α 代表采用残差的比例，不能当成概率或置信区间。预测一次前向得到未来 0.1 至 1.2 s 的单条三维路径。本次沿用 [既有合成权重](src/trajectory_predictor/weights/synthetic_adaptive.pt)，训练先学残差，再冻结 GRU 和残差头训练门控，详见[训练方法](FUSION.md)。本轮只改感知与执行链路。

一次观测保持原位，2–3 次用匀速，4 次起用模型，模型结果无效回退匀速。/trajectory_predictor/predictions 的 PredictionArray 以 header.stamp 为当前时刻，predictions 含 id、observed、method、observations、future。至少两次实测才建立外推缓存。失联后若仍收到扫描，最多 0.5 s 在最后一条预测上插值到当前时刻，单独放进 coasts，保留 last_observation，不更新实测历史。整个输入中断时没有新输出。

## 飞行对照

使用 ros1_noetic、RTX 5070 Ti、CUDA PyTorch。每组 12 场，每场先 10 帧空背景再 72 帧动态，前 60 帧有完整未来真值。每帧 3 个障碍物，形状为球、箱、圆柱，运动包括横穿、摆动、停顿折返和随机变速。未评估带目标冷启动。旧固定前端在第一场 60 个可评时刻中分别拒绝 60 和 59 帧，因此用可运行的建图 hit/clear 候选链路作为主基线。另做关闭一致性复核、补点和确认的消融，保留多视角、滚动端点、几何估计及基础关联。

- 开阔场在室内六面体中以 12,000 束模拟扫描，光心在三个轴平滑运动并改变偏航。森林使用 Planner_ws 中 MID-360 仿真录包的同戳背景与位姿。录包 10 帧预热后 48 帧往返，余下 24 帧复用周期前半段。机体沿 X 最远到 5.5 m，横向绕行，姿态不变。森林的三条原运动通道整体绕 Z 旋转 −90° 并沿 X 平移 2.75 m，避免雷达进入目标，未做树木碰撞约束。静态场仅移动雷达，不放置动态目标。
- 只截短先于背景和其他实体被命中的原有射线，不生成无回波方向的新点。每组按时间、三维真值、光心、航向、回波计数、点云 CRC32 逐帧核对。相同检测器的四种预测头还逐帧核对中心和 ID。只有对照节点接收真值。原始记录中的 mapping 键代表被测分支，实际使用哪套前端由 settings 标明。
- 按当前时刻三轴真值半尺寸各外扩 0.125 m，先最大匹配数再最小总距离。必须至少有一束目标回波，零回波仍算漏检。森林仅几何门限会多算 3 次。匹配依据中心误差，不能证明簇内每个点都属于目标。误报指未匹配输出数，ID 切换比较同一目标相邻两次成功匹配，允许中间缺测。ADE 是匹配样本未来 12 步三维误差均值，FDE 是第 12 步误差。全目标成功率以所有 2,160 次机会为分母，无检出算失败。
- 2301 用于开发和参数筛选，92173 仅复核随机轨迹变化。两种子共享背景和飞行路线。没有真实飞行、跨林地泛化或机载算力验证。ROS 每发一帧等待实测和真值预测两路返回，多组并行，报告中的 wait_ms 包含通信和等待，不代表单节点时延或实际丢帧率。

| 环境与前端，2301 | 匹配 | 有回波召回 | 误报 | 换 ID | 内部中断段 | 完全未检出轨迹 / 36 | 中心 / ADE / FDE，m |
|---|---:|---:|---:|---:|---:|---:|---|
| 开阔场 建图 | 1421 | 70.1% | 206 | 39 | 116 | 1 | .374 / .768 / 1.256 |
| 开阔场 可见性与端点 | 2008 | 99.1% | 0 | 6 | 26 | 0 | .048 / .423 / .854 |
| 开阔场 完整 | 1994 | 98.4% | 0 | 5 | 26 | 0 | .047 / .421 / .851 |
| 森林 建图 | 197 | 17.2% | 90 | 3 | 26 | 17 | .471 / .977 / 1.603 |
| 森林 可见性与端点 | 585 | 51.1% | 175 | 30 | 90 | 2 | .273 / .775 / 1.342 |
| 森林 完整 | 451 | 39.4% | 8 | 14 | 51 | 4 | .237 / .658 / 1.148 |

森林中，完整模式比基础可见性少 134 次检出、少 167 个误报。只看建图与完整前端都匹配的时刻，开阔场 1,412 次的 ADE 从 .766 降至 .404 m，森林 169 次从 .958 降至 .616 m。森林由近到远三条通道，有回波的匹配分别为 327/580、93/368、31/196。停顿折返仅 76/262。当前应优先改善稀疏回波的复核与再关联。森林身份连续性仍未解决，不能仅凭总召回提升宣称中断更少。

种子 92173 开阔场匹配 1436 → 2010，误报 114 → 5，换 ID 31 → 5。森林匹配 216 → 479，误报 115 → 8，换 ID 12 → 20。主种子纯静态飞行各 60 帧，开阔场三组均零误报，森林建图 7、可见性与端点 12、完整模式 0。

| 同一移动前端的预测方式 | 开阔场 ADE / FDE，m | 森林 ADE / FDE，m |
|---|---|---|
| CV | .510 / .983 | .668 / 1.170 |
| 直接 GRU | .433 / .872 | .669 / 1.174 |
| CV + 残差 | .426 / .859 | .661 / 1.152 |
| CV + 自适应残差 | .421 / .851 | .658 / 1.148 |

森林完整链路输出 459 个候选，其中 48 个 hold、82 个 CV、329 个 adaptive，含未匹配候选。门控在森林的平均收益有限。1.2 s 误差不超过 0.5 m 的全目标比例，开阔场 33.52%，森林 4.35%，森林纯 CV 为 4.81%。连续真值中心和稳定 ID 输入下，两场地自适应 ADE 分别 .349、.353 m。首场串行测速包含设备同步和返回 CPU，开阔场 CPU / CUDA 中位数 7.42 / 2.64 ms，森林 5.03 / 2.13 ms。首场叠加逐帧独立高斯位姿误差（各轴 2 cm、航向 0.3° 标准差），开阔场匹配保持 168，森林从 50 降至 48 并新增一次误报。

![开阔场截图](src/trajectory_predictor/results/flight/arena.png)
![森林截图](src/trajectory_predictor/results/flight/forest.png)

截图取第 3 场 3.8 s，展示同一时刻的完整检出案例。视频前 72 s 为开阔场，后 72 s 为森林，保留全部可评时刻与失败案例，显示范围外的候选参与统计。三维评价，画面为 XY 投影。

## 复现

在宿主机执行 `docker exec -it -w /root/ws/diff_core ros1_noetic bash`。以下命令在容器内执行，各启动命令分别运行。

```bash
source /opt/ros/noetic/setup.bash
catkin_make -j4
source devel/setup.bash
roslaunch trajectory_predictor mobile.launch learned:=false device:=cuda python:=/root/yopo_train/bin/python
```

本地雷达系输入增加 `cloud:=/points_deskewed sensor_frame:=lidar odom:=/lidar_odometry`，话题与坐标名按实际设置。旧 cloud.launch 保持固定视点默认值。以下命令运行同一仿真和全套 22 组 ROS 对照，绘图使用可读的中文字体文件。

```bash
roslaunch trajectory_predictor random_scene.launch flight:=true frontend:=cloud environment:=forest seed:=2301 episodes:=12 device:=cuda python:=/root/yopo_train/bin/python
cd src/Perdictor_ws/src/trajectory_predictor
bash analysis/run_flight.sh
export PYTHONPATH="$PWD/src:$PYTHONPATH" MPLBACKEND=Agg
python3 analysis/flight_plots.py --font /tmp/predict-zh.ttc
python3 analysis/flight_video.py --font /tmp/predict-zh.ttc --video
```

[前端配置](src/trajectory_predictor/config/visibility.yaml) · [跟踪配置](src/trajectory_predictor/config/cloud.yaml) · [严格评测](src/trajectory_predictor/analysis/flight_metrics.py) · [扰动与串行测速](src/trajectory_predictor/analysis/flight_stress.py) · [飞行轨迹](src/trajectory_predictor/src/perdictor/simulation/flight.py)

输出尚未包含目标尺寸、方向、协方差、动态占据或多模态分布，未修改建图、规划器与飞控。长期遮挡下需要显式未知状态与带不确定性的轨迹管理。未经进一步验证不能用这些单条轨迹承诺避障安全性。
