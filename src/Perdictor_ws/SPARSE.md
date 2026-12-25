# 森林稀疏回波检测和长遮挡身份恢复

[完整 144 秒对照](src/trajectory_predictor/results/sparse/flight.mp4) · [第 11 场三倍慢放](src/trajectory_predictor/results/sparse/return.mp4) · [完整统计](src/trajectory_predictor/results/sparse/benchmark.json) · [单机测速](src/trajectory_predictor/results/sparse/stress.json) · [主种子四份原始记录](src/trajectory_predictor/results/sparse)

本次以[上版完整重捕获前端](RECOVERY.md)为基线。两批森林轨迹共 617 个只有 1–6 个真实回波的目标时刻，匹配由 64 增至 189。遮挡前两路均跟上的 25 次长遮挡，前后同 ID 从 6 次增至 14 次。代价是全森林未匹配候选由 21 增至 47，且共同检出的目标在两组森林实验中预测误差均上升。当前方案优先稀疏感知和身份连续性。

![双种子及第十一场时间线](src/trajectory_predictor/results/sparse/benchmark.png)

## 运行链路与边界

1. [ROS 同步](src/trajectory_predictor/scripts/cloud_tracker.py) 沿用同一采样时刻的点云和雷达位姿。局部扫描需先去畸变，世界系点云直接读取。原 5,041 参数 PatchNet 保留 30 帧历史深度。新分支独立使用当前与过去回波，不读地图、raycast、目标真值、未来点云或下游预测结果。
2. [运动假设累积](src/trajectory_predictor/src/perdictor/frontend/accumulation.py) 以当前 10 m 内原分数至少 0.0006 的端点为锚，在最多 5 帧、0.55 s 的历史上回推。匀速假设为静止加水平 8 方向 × 1.0 和 2.5 m/s。每帧保留至多 192 个得分最高的历史候选，全部历史点另建空间索引。GPU 对每一速度 v 和时间差 Δt 批量查询 p − vΔt 与历史候选 q 的距离。每帧贡献取 max[√score(q) × max(0, 1 − 距离 / 0.25 m)]，同一速度跨帧求和。只累积空间证据，不把历史点写回当前实测点簇。每次最多 512 个锚点，CPU 的 cKDTree 负责局部近邻查询。
3. 第二个网络 SparseNet 接收 68 维特征，包含量程和原分数对数、当前 12 邻点的 48 维相对几何与分数、5 帧的最近和第 12 近表面距离及可见标志、静止累计支持、最佳运动累计支持与单帧峰值。网络为 68 → 48 → 48 → 1，两个 SiLU 隐藏层，共 5,713 参数。[训练](src/trajectory_predictor/analysis/train_sparse.py) 固定上版 PatchNet，用种子 51223 的 36 场森林和 4 场开阔环境数据，验证用 51224 的 6 场森林。监督来自激光束首交，含逐点及整帧位姿扰动。保留正类和约 22% 负类，校正抽样先验，AdamW 训练 20 轮按验证 BCE 选权重。合计 1,153,676 个训练样本，321,780 个正例。[训练记录](src/trajectory_predictor/results/sparse/training.json) · [权重](src/trajectory_predictor/weights/sparse.pt)
4. [检测融合](src/trajectory_predictor/src/perdictor/frontend/recovery.py) 保留旧前端强弱掩码。附加证据要求 PatchNet 分数至少 0.005，SparseNet 至少 0.70 可补入强点，至少 0.13 可在预测邻域内补弱点。仍需 3–4 个强点独立起跟。1–2 点仅支持 0.4 s 内、预测距离不超过 0.6 m 的续跟。少于 6 点时沿视线补偿 0.8 倍半厚度先验。没有当前回波不能产生实测目标。启动或超过 1 s 的扫描断流后，清除时序及身份历史并重新预热 10 帧。
5. [交互多模型与几何记忆](src/trajectory_predictor/src/perdictor/frontend/interaction.py) 对每个 ID 维护三维位置速度的匀速、指数制动两个模型，制动时间常数 0.32 s。按上次和本次真实观测的间隔计算模型转移，向 0.65 / 0.35 的先验分布回归，时间常数 0.7 s。混合含均值离散项的协方差，分别传播和校正，根据位置创新的高斯似然归一化模型权重。搜索采用后验加权中心，关联比较加权位置及两个分别外推的候选，单模型距离加上 −0.12 m × log(模型权重) 的代价。保留原中心滤波器作为对外测量输出。
6. 失联超过 0.4 s 后，比较当前可见宽高与历史尺度下界，对超出历史尺寸的部分及可靠球面、柱面冲突加价。少点簇不强判类别。多假设在当前帧按最小代价合并，经位移、速度、年龄门限及强弱两轮匈牙利分配得到唯一匹配。未维护跨帧的多棵全局关联树。经运动一致更新且在常规期限内确认遮挡的轨迹，内部身份保留上限从 3 s 延至 4 s。未证实遮挡时仍为 0.8 s。实际缺测外推最多 0.5 s，长遮挡后即使恢复原 ID 也要重新积累轨迹历史。
7. 下游仍为[匀速基线、GRU 残差和逐步门控](FLIGHT.md)，11,616 参数，8 槽历史，未来 12 步共 1.2 s。两个点级分类器和预测模型共 22,370 个参数。预测器没有使用稀疏点的置信度或多模型协方差。

## 实验口径

ros1_noetic，RTX 5070 Ti。主种子 2301 每个场地 4 组动态对照、2 组空场。复核种子 92173 各 2 组动态对照，合计 16 组 ROS 运行。每组动态实验 12 场，10 Hz，10 帧预热和 72 帧运动，前 60 帧有完整未来真值。每场箱、球、柱 3 个移动目标，每组 2160 个目标时刻。沿用 MID-360 仿真森林静态背景、固定姿态往返航线及开阔场平移和偏航，障碍物横穿、转向、停顿折返、随机变速。森林 48 帧往返后复用前半段，未约束目标与树木碰撞。训练与验证复用场景和航线，复核种子只改变目标运动和尺寸，不能证明对其他林地或真实无人机的泛化。

[评估](src/trajectory_predictor/analysis/sparse_metrics.py) 检查飞行模式、所有开关、真值、位姿、帧序和点云 CRC。主种子两场地基线的实测、预测与外推逐帧等于上版归档。主种子用于开发选参，复核种子用于对照。只在当前有回波的真值和当前实测之间作三维一对一匹配，逐轴门限为真值半尺寸加 0.125 m。几何命中不能保证簇内每个点都来自真值。外推不计分。误报是未分配实测候选，包含定位越界和重复检测。

| 场地与种子 | 有回波时刻 | 匹配 | 1–6 点匹配 | 误报 | 换号 | 跨目标复用 ID | 一致匹配 |
|---|---:|---:|---:|---:|---:|---:|---:|
| 森林 2301 | 1144 | 774 → 852 | 32 → 85 / 303 | 8 → 15 | 21 → 4 | 6 → 0 | 723 → 828 |
| 森林 92173 | 1245 | 844 → 958 | 32 → 104 / 314 | 13 → 32 | 16 → 23 | 8 → 7 | 816 → 848 |
| 开阔 2301 | 2027 | 2001 → 2011 | 23 → 31 / 45 | 0 → 0 | 4 → 4 | 0 → 0 | 1934 → 1934 |
| 开阔 92173 | 2055 | 2016 → 2023 | 14 → 23 / 36 | 2 → 5 | 0 → 0 | 0 → 0 | 2016 → 2023 |

换号沿每个真值比较相邻两次实测 ID，跨目标复用沿各 ID 比较先后匹配的真值。一致匹配按场次固定全局一对一配对后的匹配总数。森林有回波召回 67.73% → 75.76%，实测精确率 98.72% → 97.47%。首末实测之间的缺测段数由 222 增至 248，间歇性检出仍然存在。两个场地静态飞行各 82 帧含预热，新旧均零候选。

### 稀疏分层与主种子消融

| 森林真实回波数 | 总时刻 | 上版匹配 | 本版匹配 |
|---|---:|---:|---:|
| 1 | 165 | 0 | 16 |
| 2 | 131 | 4 | 24 |
| 3 | 103 | 6 | 32 |
| 4 | 81 | 12 | 29 |
| 5 | 71 | 19 | 46 |
| 6 | 66 | 23 | 42 |

| 森林 2301 累积启用 | 1–6 点匹配 | 总匹配 | 误报 | 换号 | 跨目标复用 | 长遮挡同号 / 26 |
|---|---:|---:|---:|---:|---:|---:|
| 上版 | 32 | 774 | 8 | 21 | 6 | 2 |
| 加跨帧累积、分类和少点中心补偿 | 81 | 850 | 15 | 12 | 2 | 10 |
| 加 IMM | 84 | 851 | 15 | 9 | 1 | 10 |
| 加几何重关联与延长身份保留 | 85 | 852 | 15 | 4 | 0 | 10 |

主种子的长遮挡保号增量已经出现在第一步。后续两步主要减少换号，未进一步增加长遮挡保号。第一步包含多个改动，无法单独归因于速度补偿。对照中曾尝试隔离稳定强簇旁的弱点，离线主种子换号从 4 次升至 11–14 次，未纳入最终配置。

### 几何确认的遮挡

逐束重建首交并校验扫描字节，只有失联期间每一帧均存在实际指向真值但先被更近表面截获的方向才计入。排除开头和结尾不完整区间。失联前后各沿紧邻的连续有回波区间查最多 3 帧，取最近实测 ID。长遮挡至少连续 8 个零回波帧。共同跟踪只保留两方案失联前均已实测的同一事件。所有长遮挡同号案例在零回波期间均未匹配到别的真值。

| 森林 | 全部遮挡同号 | 长遮挡同号 | 共同跟踪长遮挡同号 |
|---|---:|---:|---:|
| 2301 | 48 → 68 / 153 | 2 → 10 / 26 | 2 → 6 / 12 |
| 92173 | 61 → 78 / 163 | 4 → 9 / 17 | 4 → 8 / 13 |
| 合计 | 109 → 146 / 316 | 6 → 19 / 43 | 6 → 14 / 25 |

按遮挡时长分层，0.8–1.4 s 同号 4 → 13 / 26，1.5–1.9 s 同号 1 → 4 / 14，2 s 及以上同号 1 → 2 / 3。没有达到 3 s 的完整几何确认事件，不能由此推断 4 s 实际恢复能力。单元测试单独验证了 4 s 的过期边界。

完整视频 01:12 开始森林，02:12 开始森林第 11 场。该场箱体在 3.0–4.5 s 和 4.8–5.6 s 连续两次完全遮挡。上版先用 #46，最终以 #45 返回。本版在 4.7 s 和 5.7 s 恢复 #38。编号只能沿同一方案比较。以下为第 3 场 5.7 s，圆柱仅 5 束，匹配从 1 个增至 3 个，但预测方向有偏差。灰点仅展示光心上下 1.3 m。

![森林稀疏帧](src/trajectory_predictor/results/sparse/forest.png)
![开阔场](src/trajectory_predictor/results/sparse/arena.png)

## 预测与速度

平均位移误差 ADE 取未来 12 步的均值，末端位移误差 FDE 取第 12 步，单位米。共同样本仅比较同一时刻均检出的同一目标。全目标成功率分母为 2160，要求实测匹配且 1.2 s 位置误差不超过 0.5 m。

| 场地及种子 | 各自匹配 ADE / FDE | 共同匹配数 | 共同 ADE / FDE | 全目标成功率 |
|---|---|---:|---|---:|
| 森林 2301 | .690 / 1.213 → .743 / 1.288 | 757 | .684 / 1.203 → .720 / 1.254 | 7.55% → 6.62% |
| 森林 92173 | .739 / 1.277 → .784 / 1.357 | 830 | .738 / 1.275 → .767 / 1.345 | 5.97% → 5.51% |
| 开阔 2301 | .423 / .856 → .422 / .855 | 2001 | .423 / .856 → .421 / .853 | 34.54% → 34.91% |
| 开阔 92173 | .481 / .971 → .475 / .960 | 2014 | .480 / .969 → .474 / .958 | 35.28% → 36.30% |

森林共同样本误差也变大，新增难例不能完全解释退化。建议后续优先把中心测量质量传入速度拟合与 GRU 门控，单独验证低点数更新后的速度跳变。尚未进行规划闭环和机载验证。

[首场串行测速](src/trajectory_predictor/results/sparse/stress.json) 含前端全部 CPU/GPU 步骤、同步和中心返回，排除预热、ROS 和下游预测。森林新方案单线程 CPU 中位数 42.86 ms，CUDA 中位 / P95 为 17.67 / 20.19 ms，上版 CUDA 中位 10.07 ms。开阔场为 39.34 ms、20.96 / 28.37 ms 和 13.36 ms。逐帧高斯扰动平移各轴标准差 2 cm、偏航 0.3° 时，森林上版 64 次匹配、2 次误报，本版 69 次匹配、1 次误报。只测首场，不能代表整体误报率。ROS 基准逐帧等待两条链路并在多端口并行执行，报告内 wait_ms 不等于实际部署延迟。

## 在 ros1_noetic 复现

容器内已有工作区构建结果。以下部署和仿真命令分开运行。mobile.launch 现默认启用[质量感知预测](QUALITY.md)，复现本页方案加 `quality:=false screen:=false refine:=false`，回到更早的重捕获方案加 `accumulate:=false imm:=false reidentify:=false`。random_scene.launch 继续显式指定开关。运行时参数见[配置](src/trajectory_predictor/config/recovery.yaml)。

```bash
cd /root/ws/diff_core
source devel/setup.bash
roslaunch trajectory_predictor mobile.launch quality:=false screen:=false refine:=false device:=cuda python:=/root/yopo_train/bin/python
roslaunch trajectory_predictor random_scene.launch flight:=true frontend:=cloud learned:=true accumulate:=true imm:=true reidentify:=true environment:=forest seed:=2301 episodes:=12 device:=cuda python:=/root/yopo_train/bin/python report:=/tmp/sparse.json.gz rviz:=true
```

下列命令复现全部 16 组实验，更新 results/sparse 中的同名产物。字体参数指向容器中可读取的中文字体。CUDA Python 负责模型，系统 Python 读取 rosbag 和绘制数据。

```bash
cd /root/ws/diff_core
source devel/setup.bash
cd src/Perdictor_ws/src/trajectory_predictor
export PYTHONPATH="$PWD/src:$PWD/analysis:$PYTHONPATH" MPLBACKEND=Agg OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
out=$(mktemp -d)
bash analysis/run_sparse.sh "$out"
python3 analysis/sparse_metrics.py "$out"
python3 analysis/flight_stress.py "$out/stress.npz" --prepare
/root/yopo_train/bin/python analysis/flight_stress.py "$out/stress.npz" --sparse
python3 analysis/sparse_plots.py --font /tmp/predict-zh.ttc
python3 analysis/flight_video.py --font /tmp/predict-zh.ttc --sparse --video
ffmpeg -ss 132 -i results/sparse/flight.mp4 -vf 'trim=end_frame=60,setpts=3*(PTS-STARTPTS),fps=10,tpad=stop_mode=clone:stop=4' -frames:v 180 -an -c:v libx264 -crf 16 -movflags +faststart -y results/sparse/return.mp4
python3 -m unittest discover tests
/root/yopo_train/bin/python -m unittest discover tests
rostest trajectory_predictor mobile.test device:=cuda python:=/root/yopo_train/bin/python
```

可选训练步骤会覆盖 SparseNet 权重和训练记录，之后需重新评估。

```bash
python3 analysis/train_patch.py "$out/bg.npz" --prepare
/root/yopo_train/bin/python analysis/train_sparse.py "$out/bg.npz"
```
