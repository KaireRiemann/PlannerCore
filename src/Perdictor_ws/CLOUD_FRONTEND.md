# 固定视点的独立动态点云前端

[144 秒新旧对照视频](src/trajectory_predictor/results/cloud/cloud_comparison.mp4) · [全量指标](src/trajectory_predictor/results/cloud/benchmark.json) · [CPU、CUDA 与扰动](src/trajectory_predictor/results/cloud/stress.json) · [移动视点负对照](src/trajectory_predictor/results/cloud/viewpoint.json)

**适用范围为固定雷达或固定悬停视点。** 初始 10 帧需要空场背景。参考表面来自世界系点云的历史端点。新视角、刚放下的静物和真实运动可能产生同类前景，当前输出表示“相对参考新增且有当前回波的目标”。保留原 Mapping 默认链路。需要显式选择 `frontend:=cloud`，新链路不启动 `boundary_mapping`，不读取任何命中、穿越、占据或 raycast 结果。

![森林同帧对照](src/trajectory_predictor/results/cloud/forest.png)

左侧为旧建图观测，右侧为独立前端。实心点是滤波中心，空心点是预测终点，虚线是未来真值，红叉单列缺测估计。视频从 0 秒开始为开阔场，从 72 秒开始为森林。两段均按原时钟展示 12 场 × 60 个可评时刻。视频画 XY 投影，所有距离统计使用三维欧氏距离。

## 运行

在宿主机进入已有容器，ROS master 使用空闲端口。显示 RViz 需要 X11，去掉 `rviz:=true` 可无界面运行。

```bash
docker exec -it -w /root/ws/diff_core ros1_noetic bash
source /opt/ros/noetic/setup.bash
catkin_make -j4
source devel/setup.bash
export ROS_MASTER_URI=http://localhost:12251
roslaunch -p 12251 trajectory_predictor random_scene.launch frontend:=cloud \
    environment:=forest seed:=2301 episodes:=12 mode:=adaptive rviz:=true \
    device:=cuda python:=/root/yopo_train/bin/python
```

改用 `environment:=arena` 可以独立运行开阔场。改用 `frontend:=mapping` 选择旧链路。`geometry:=false fusion:=false` 使用新前端的点簇质心，`geometry:=true fusion:=false` 仅增加几何拟合，默认两项都开。测试仍有独立的真值对照节点，当前真值不会流向被测前端。为兼容已有评价工具，存档中 `mapping` 键表示被测分支，真实来源见 `settings.frontend`。

### 接入已有点云

在已经启动 ROS master 的同一环境中，分别启动以下两个节点。只做检测时仅需第一条。实际传感器外参须在上游处理。

```bash
roslaunch trajectory_predictor cloud.launch cloud:=/cloud_registered odom:=/Odometry \
    device:=cuda python:=/root/yopo_train/bin/python
roslaunch trajectory_predictor predictor.launch input:=targets targets:=/cloud_tracker/targets \
    device:=cuda python:=/root/yopo_train/bin/python
```

- 点云与雷达光心的 Odometry 必须同戳、同一世界系，默认 `world`。点云格式为小端 float32 XYZ，位置单位米。默认处理以世界原点为中心、各轴绝对值小于 10 m 的立方体。参考视点以第一帧有效点云为准。
- [cloud_tracker](src/trajectory_predictor/scripts/cloud_tracker.py) 发布 `/cloud_tracker/targets`。仅含当前真实回波支持的 ID 和估计中心。初始标定或没有目标时发布空数组。位姿离开标定光心超过 0.05 m 或参考系错误时拒绝发布并记录错误。超过 1 s 未收到有效帧后恢复原位会重新标定。移到新的固定位置须重启并清场。配置阈值见 [cloud.yaml](src/trajectory_predictor/config/cloud.yaml)。
- 预测器输出 `/trajectory_predictor/predictions`，关联 ID 最多保留 0.8 s，预测器的历史和 `coasts` 有独立的 0.5 s 上限。更长间隔重现时即使身份相同，也从保持位置阶段重新累计。输入流停止不会触发新外推。空数组、失联和过期消息均不能当作通行许可。

## 设计与参考

- [LiDAR-MOS 论文](https://arxiv.org/abs/2105.08971) 和 [PRBonn/LiDAR-MOS](https://github.com/PRBonn/LiDAR-MOS) 提供利用时序扫描区分运动与背景的思路。[表面筛选](src/trajectory_predictor/src/perdictor/frontend/surface.py) 直接累积静态端点，在 GPU 上以 7.5 cm 格和一格邻域容差并行查找。校准后冻结背景，保留停顿中的目标。没有训练语义分割网络。
- [几何中心](src/trajectory_predictor/src/perdictor/frontend/geometry.py) 先以细格简化邻接图，压缩高度后以 0.65 m 连接距离聚类。保留原始点用于批量解球面与竖直圆柱侧面。拟合检查支持数、条件、尺度和曲面残差。退化时用观测边界中点及单侧可见面的 0.35 m 半厚度先验。该先验与模拟目标尺度接近，通用形状和噪声下精度会变化。
- [AB3DMOT 论文](https://arxiv.org/abs/2008.08063) 和 [官方实现](https://github.com/xinshuoweng/AB3DMOT) 启发匀速 Kalman 预测及匈牙利分配。[ByteTrack 论文](https://arxiv.org/abs/2110.06864) 和 [官方实现](https://github.com/FoundationVision/ByteTrack) 启发高低支持度分轮匹配。[跟踪器](src/trajectory_predictor/src/perdictor/frontend/tracks.py) 先匹配至少 4 点的强簇，1～3 点的弱簇只续跟，不建号。根据实际时间传播位置与速度协方差，使用 Joseph 更新。
- 融合时缓存最近 3 次真实点簇，按各自估计中心去除水平平移，再对齐到本帧预测位置，和当前簇合并。高度使用短窗绝对上下界，可靠球面拟合直接保留，圆柱保留拟合的水平圆心。当前不补偿旋转，快速升降时会滞后。无当前回波时禁止用历史点云制造新观测。

## 对照与消融

沿用[上一轮场景定义](RANDOM_SCENES.md)、冻结的 1729 号模型权重、10 Hz 采样、1.2 s 预测时域。每个环境每种方案 984 帧，包括 12 段预热及尾部标签。计分取每场前 60 个动态时刻，三目标共 2,160 次机会。以当前中心落在真值各轴半尺寸加 0.125 m 内做一对一分配。按当前测量匹配选择样本，缺测外推不进入匹配数和预测误差。间断段是首次至末次匹配之间的连续失配区间。换号跨缺帧比较上次匹配 ID。

主种子 2301 的两种背景各跑 7 种组合，追加种子 92173 各跑新旧前端，共 18 次正式 CUDA 回放。按场次比对真值、同戳、各目标截获束数和 ROS 点云数据 CRC32。切换预测模型时还核对目标中心及 ID。原前端两环境各 984 帧输出与历史存档逐项相同。加入视点检查后又重跑新前端两环境各 984 帧，输出逐项不变。主种子参与了连接距离选择，第二种子只验证未参与调参的轨迹，仍复用相同背景和射线模型。

![分形状、深度和时域的基准](src/trajectory_predictor/results/cloud/benchmark.png)

| 指标 | 开阔场原版 | 开阔场独立 | 森林原版 | 森林独立 |
|---|---:|---:|---:|---:|
| 当前匹配 / 2,160 | 1,460 | 2,044 | 892 | 1,687 |
| 当前匹配率 | 67.6% | 94.6% | 41.3% | 78.1% |
| 完全无目标回波 | 112 | 112 | 369 | 369 |
| 有回波但未匹配 | 588 | 4 | 899 | 104 |
| 额外未配对候选 | 16 | 1 | 17 | 25 |
| 内部间断段数 | 113 | 29 | 88 | 66 |
| 最长内部间断帧数 | 44 | 13 | 36 | 30 |
| 换 ID 次数 | 33 | 4 | 34 | 15 |
| 在门内的同 ID 缺测外推 | 229 | 79 | 211 | 153 |
| 中心平均误差 m | 0.364 | 0.032 | 0.421 | 0.189 |
| 轨迹 ADE m | 0.743 | 0.410 | 0.859 | 0.619 |
| 轨迹 FDE m | 1.232 | 0.842 | 1.403 | 1.135 |
| 末端 P95 m | 2.799 | 1.986 | 3.405 | 2.700 |
| 全量 0.3 s 误差 ≤ 0.5 m | 45.3% | 92.7% | 21.7% | 64.4% |
| 全量 0.6 s 误差 ≤ 0.5 m | 28.2% | 70.4% | 13.8% | 42.8% |
| 全量 1.2 s 误差 ≤ 0.5 m | 10.8% | 36.4% | 4.7% | 18.3% |

全量比例要求有当前匹配，分母包括漏检。0.5 m 为比较阈值，不代表安全距离。开阔场共同匹配 1,459 次，ADE 从 0.743 降至 0.401 m，新增 585 次、丢失 1 次。森林共同匹配 891 次，ADE 从 0.859 降至 0.532 m，新增 796 次、丢失 1 次。两环境均未在零回波目标上取得虚假匹配。额外候选含重复碎片和定位超门限，不能一概解释为静态误报。

![每一帧的漏检和换号](src/trajectory_predictor/results/cloud/tracking.png)

### 同一自适应模型下拆解前端

| 场地 | 独立前端配置 | 匹配 | 额外候选 | 换 ID | 中心误差 m | ADE m |
|---|---|---:|---:|---:|---:|---:|
| 开阔 | 质心 + 滤波 | 2,046 | 0 | 4 | 0.290 | 0.556 |
| 开阔 | 加几何估计 | 2,044 | 1 | 5 | 0.025 | 0.412 |
| 开阔 | 再加时序融合 | 2,044 | 1 | 4 | 0.032 | 0.410 |
| 森林 | 质心 + 滤波 | 1,709 | 6 | 21 | 0.387 | 0.719 |
| 森林 | 加几何估计 | 1,692 | 19 | 16 | 0.203 | 0.617 |
| 森林 | 再加时序融合 | 1,687 | 25 | 15 | 0.189 | 0.619 |

主要召回改善来自独立端点检测。几何估计贡献了主要定位增益。四帧融合对森林中心和换号有帮助，但比单帧几何少匹配 5 次，多出 6 个额外候选，ADE 略升。开阔场中心精度也略降。若以召回为第一目标，质心方案值得保留对照。早期 0.44 m 连接距离造成更多箱体碎片，改为 0.65 m 后主种子森林额外候选从 60 降至 25，相邻目标间距小于门限时仍可能合并。

### 完整前端下的四套预测器

| 模型 | 开阔 ADE / FDE / 末端 P95，m | 森林 ADE / FDE / 末端 P95，m |
|---|---|---|
| CV | 0.497 / 0.968 / 2.237 | 0.651 / 1.166 / 2.506 |
| 直接回归 | 0.423 / 0.865 / 1.930 | 0.628 / 1.148 / 2.681 |
| 纯残差 | 0.416 / 0.853 / 1.987 | 0.622 / 1.141 / 2.700 |
| 自适应 | 0.410 / 0.842 / 1.986 | 0.619 / 1.135 / 2.700 |

预测误差统计包含历史不足时的 hold 和 CV。自适应平均误差较低，森林末端 P95 仍高于 CV。森林两版原始预测和新前端检测在视频中均按实际输出绘制，包括未匹配的额外候选。

### 第二个随机种子 92173

| 场地 | 匹配率 | 间断段 | 换 ID | 中心误差 m | ADE m |
|---|---:|---:|---:|---:|---:|
| 开阔 | 65.5% → 94.6% | 140 → 24 | 23 → 5 | 0.378 → 0.042 | 0.818 → 0.472 |
| 森林 | 43.2% → 81.7% | 114 → 55 | 31 → 13 | 0.422 → 0.164 | 0.868 → 0.614 |

![开阔场同帧对照](src/trajectory_predictor/results/cloud/arena.png)

## 速度、扰动及适用条件

在 Ryzen 7 9700X 单线程和 RTX 5070 Ti 上，用同一 PyTorch 环境独立重放。单帧约 6,500～12,000 束，计时包含端点传输、几何拟合、聚类、关联和同步，排除预热、ROS 与网络。GPU 承担静态表面构建和查询、批量球柱拟合及预测。CPU 承担稀疏图、分配和小矩阵状态更新。原始两组 CPU、CUDA 的匹配数和中心平均误差一致。

| 场地 | CPU P50 / P95 / P99，ms | CUDA P50 / P95 / P99，ms |
|---|---|---|
| 开阔 | 1.462 / 3.143 / 3.666 | 1.810 / 2.190 / 2.637 |
| 森林 | 0.989 / 1.159 / 1.219 | 1.462 / 1.677 / 1.875 |

小规模点云下 CPU 中位耗时更短。成组 CUDA 回放采用多个独立 ROS master 并行运行。记录的 `ros_wait_ms` 从发布开始到两路消息都收到为止，包含调度竞争和真值对照节点，不用于推算单节点实时能力。

- 纯静态测试每环境各 720 帧，原始和每轴 2 cm 高斯扰动下均无额外候选。扰动同样作用于校准帧。加入动态目标并扰动后，开阔场匹配 2,042 次、中心误差 0.159 m，森林匹配 1,671 次、中心误差 0.299 m。解析球柱模型在无噪声仿真上有优势，实测噪声会削弱几何拟合。
- 原始森林录包中雷达移动时，放开视点限制的 51 个有效静态帧累计产生 1,481 个误候选。默认保护拒绝 47 个移位帧，另外 14 帧为初始及返回后重新校准。该负对照没有有效移动视点预测，绝不能将其解读为移动时零误报。飞行中还需要可见性建模和多视角静态参考。姿态变化也可能暴露新表面，当前只检查光心平移。
- 森林复用同一组扫描，未模拟碰撞、旋转目标或新背景。时刻窗口有重叠，两种随机种子无法证明真实部署的泛化或避障可靠性。

## 复测

在容器中加载 Noetic 和工作区后运行。需保留 [森林录包](../Mapping_ws/FOREST_MAPPING.md)，自带主种子两份新前端逐帧记录及全部 18 组汇总。[批处理脚本](src/trajectory_predictor/analysis/run_cloud.sh) 在临时目录保存全部原始记录，并更新仓库结果。旧版记录位于 [random](src/trajectory_predictor/results/random)，用作逐帧一致性校验。首次正式实验使用多个 master，复现脚本顺序执行，等待时长会因系统负载而异。

```bash
cd /root/ws/diff_core/src/Perdictor_ws/src/trajectory_predictor
export PYTHONPATH="$PWD/src:$PYTHONPATH" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
bash analysis/run_cloud.sh
export MPLBACKEND=Agg
python3 analysis/cloud_plots.py --font /tmp/predict-zh.ttc
python3 analysis/cloud_video.py --font /tmp/predict-zh.ttc --video
```

直接使用仓库记录重绘时可跳过批处理。字体可替换为本机的中文字体文件，视频需 FFmpeg。统计工具位于 [cloud_metrics.py](src/trajectory_predictor/analysis/cloud_metrics.py)。
