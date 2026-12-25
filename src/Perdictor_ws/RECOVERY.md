# 森林移动雷达的稀疏检测与遮挡恢复

本页保留上版结果。当前 mobile.launch 默认启用[跨帧累积、IMM 和几何重关联](SPARSE.md)。复现本页结果需关闭三项新增功能。

[144 秒同帧回放](src/trajectory_predictor/results/recovery/flight.mp4) · [第 8 场三倍慢放](src/trajectory_predictor/results/recovery/return.mp4) · [双种子指标](src/trajectory_predictor/results/recovery/benchmark.json) · [逐束遮挡复核](src/trajectory_predictor/results/recovery/occlusion.json) · [串行测速与扰动](src/trajectory_predictor/results/recovery/stress.json) · [主种子逐帧数据](src/trajectory_predictor/results/recovery)

合并两组森林随机目标，有回波时的匹配由 930/2389 提升至 1618/2389。改善集中在 7 个及以上回波。遮挡前双方均跟踪的 88 次事件中，前后身份一致从 51 次增至 58 次。长遮挡和极稀疏回波仍是明显短板。

![按回波数统计及全部目标的匹配时间线](src/trajectory_predictor/results/recovery/benchmark.png)

## 实际运行链路

1. [ROS 接入](src/trajectory_predictor/scripts/cloud_tracker.py) 按采样戳精确同步点云和雷达里程计。世界系回波直接使用，已去畸变的本地点云按同刻姿态和光心变换至世界系。检测只用这两种输入，不读取真值、静态占据或 raycast 更新。扫描间断超过 1 s 重置，启动和重置后先积累 10 帧非空扫描，期间发布空观测。
2. [历史深度与点簇编码](src/trajectory_predictor/src/perdictor/frontend/temporal.py) 将当前端点投到各历史光心的世界轴全景图，最多 30 张 520 × 260 深度图，3 × 3 邻域取最近面。按过去 (0, 0.3]、(0.3, 1]、(1, 3] s 分带，统计有效覆盖、历史更近、同面、当前更近和当前明显更近的帧占比。近远分界 ±0.10 m，强前景差值大于 0.35 m。特征读完才加入当前帧。新版替代旧版滚动端点栅格和固定票数筛选，保留同一飞行与预测接口。
3. 每个回波取 15 维自身统计、0.40 m 内至多 8 个邻点的 15 维汇总、8 × 3 维局部几何（平面间距、高差绝对值、量程差绝对值）。邻居缺位时，时间特征补零，归一化几何补 1。PatchNet 对每个点输出一个前景分数，54 → 48 → 48 → 1，两层 SiLU，末端 sigmoid，共 5,041 参数。时间信息来自显式缓存。GPU 批量完成投影、特征归约、分类、视锥检查、局部距离和曲面拟合。CPU 负责 cKDTree 近邻、聚类、分配和小矩阵滤波。
4. [自适应检测](src/trajectory_predictor/src/perdictor/frontend/recovery.py) 限定半径 10 m。强回波门限从 3 m 内的 0.65 线性降至 6 m 及以远的 0.55。起跟所需强点数为 max(3, ceil(4 × (3/max(3,d))²))，d 为簇中心距离，单位米。按水平连通及压缩高度聚类后估计球、柱或部分可见中心。对未成功拟合曲面的稀疏簇，强点数从 0 到 60 时噪声倍率从 3 降到 1。
5. **已有轨迹引导搜索。** 用六维位置速度滤波器预测当前中心，分数至少 0.30 的弱点只能在半径 min(0.95, 0.425 + 0.45 Δt) m 的邻域参与补点，Δt 为距末次实测的秒数。先匹配强簇，再用其余 ID 匹配弱簇。只有强簇可起跟。完整模式中 1–2 点簇只允许在 0.4 s 内且距预测不超过 0.6 m 时续跟。预测引导来自滤波器，避免将下游神经网络输出作为测量反馈。
6. **遮挡保号。** 常规期限 0.8 s。有过运动一致更新的轨迹，在常规期限内若预测视锥有至少 4 束，且至少一半回波比预测中心近 0.35 m 以上，可保留至末次实测后 3 s。无覆盖不触发延长。超过 0.55 s 后搜索与关联用衰减速度，额外约束距末次实测位置的位移，按失联时间和位移加价。新实测解除休眠。保号只保留内部关联资格，无点时不发布实测。
7. **轨迹预测沿用原有模型。** `/cloud_tracker/targets` 发布 ID 和世界系中心。[预测流](src/trajectory_predictor/src/perdictor/runtime/stream.py) 对最近 8 个时槽做带掩码匀速拟合。11 维历史输入经过隐藏宽度 48 的 GRU，线性层输出 12 个三维残差，31 → 24 → 12 的门控逐时刻调节残差，叠加到物理基线上。共 11,616 参数，未来 0.1–1.2 s。缺测外推最多 0.5 s，长间隔后即使恢复同一 ID 也需重新积累历史。详见[预测网络与传感器约定](FLIGHT.md)。

[分类训练](src/trajectory_predictor/analysis/train_patch.py) 使用仿真逐束首交标签，训练种子 41607，森林 36 场、开阔场 6 场，验证种子 41608，森林 4 场。输入不含绝对坐标或真值身份。训练保留全部正例和约 10% 负例，在损失中校正抽样先验。加入逐点噪声和逐帧整云与光心的同步扰动，平移各轴标准差最高 4 cm，偏航最高 0.6°。共 2,782,515 个训练样本，401,007 个正例。AdamW 学习率 0.003，批量 4096，22 轮中按完整验证集 BCE 最低保存[权重](src/trajectory_predictor/weights/temporal_patch.pt)。[训练记录](src/trajectory_predictor/results/recovery/training.json)与轨迹网络权重独立。

## 两场地、两种子、18 组 ROS 实验

在 ros1_noetic 和 RTX 5070 Ti 上沿用[原飞行环境](FLIGHT.md)。开发种子 2301 每个环境跑五种配置及两组空场，复核种子 92173 各跑原版与完整版。每组动态实验 12 场，每场 10 帧空场预热、72 帧三目标同时运动，10 Hz。前 60 帧有完整未来，每组有 2,160 个目标时刻。开阔场机体平移和偏航，森林使用 MID-360 仿真包的固定姿态往返航线，48 帧后重复前 24 帧。球、箱、柱采用相同通道的横穿、变向、停顿折返和随机变速，无树木碰撞约束。训练和测试共享环境、飞行路线及生成器，复核只覆盖随机障碍物变化，无法证明跨林地泛化。

[评估](src/trajectory_predictor/analysis/recovery_metrics.py) 校验轨迹、光心、航向、点云 CRC 及开关，主种子旧版输出与上次归档逐帧相同。每帧只在实际截获至少一束的真值和实测候选之间做一对一分配，逐轴门限为真值半尺寸加 0.125 m。匹配只说明几何相符，不能保证候选的所有点都属于目标。外推不计入匹配。误报为未分配实测候选数，换号按各真值相邻两次成功匹配的 ID 变化计。一致匹配数对每场的真值与 ID 再做一次全局一对一分配，统计能由固定配对解释的匹配帧。

| 环境和种子 | 有回波帧 | 实测匹配 | 有回波漏检 | 误报 | 换号 | 一致匹配 | 从未匹配的目标 / 36 |
|---|---:|---:|---:|---:|---:|---:|---:|
| 森林 2301 | 1144 | 451 → 774 | 693 → 370 | 8 → 8 | 14 → 21 | 414 → 723 | 4 → 2 |
| 森林 92173 | 1245 | 479 → 844 | 766 → 401 | 8 → 13 | 20 → 16 | 425 → 816 | 8 → 3 |
| 开阔 2301 | 2027 | 1994 → 2001 | 33 → 26 | 0 → 0 | 5 → 4 | 1929 → 1934 | 0 → 0 |
| 开阔 92173 | 2055 | 2010 → 2016 | 45 → 39 | 5 → 2 | 5 → 0 | 1958 → 2016 | 0 → 0 |

主种子森林新增 343 个匹配，失去 20 个原有匹配。1–3 点分组由 11/191 降到 6/191，4–6 点由 20/112 增至 26/112，7–13 点由 39/151 增至 95/151。两个种子森林总误报从 16 增至 21，绝对换号从 34 增至 37。首末匹配间的缺测段数从 51、56 增至 97、125，包含更早起跟、更晚重现和间歇命中造成的新增空段。两个环境各自空场 82 帧含预热，前后均零候选。

### 逐项开启，主种子森林

| 累积方案 | 匹配 | 误报 | 换号 | 一致匹配 | 1.2 s 全目标命中率 |
|---|---:|---:|---:|---:|---:|
| 原移动前端 | 451 | 8 | 14 | 414 | 4.35% |
| 时序分类替换前景筛选 | 729 | 18 | 37 | 582 | 6.85% |
| 加距离门限和噪声调节 | 746 | 14 | 36 | 608 | 7.13% |
| 加预测邻域补点 | 773 | 18 | 36 | 654 | 7.18% |
| 加遮挡保号、衰减预测与关联限制 | 774 | 8 | 21 | 723 | 7.55% |

主要检测收益来自时序分类前端替换。最后一步对检出总数只增加 1，对误报、换号及一致匹配作用更大。该步同时改变关联代价和寿命，不能把改善全部归于延长超时。开阔场同序匹配数为 1994、1995、2002、2004、2001，全部无误报。完整配置在开阔场没有取得最高召回。

### 遮挡与重捕获

[离线遮挡核验](src/trajectory_predictor/analysis/forest_occlusion.py) 将录包中有回波的光束方向延长，若方向穿过真值几何体但被其他表面截获，标为被挡。仅用于计分。两个种子森林中 1016、915 个零回波目标帧里，979、887 个有被挡方向，另有 37、28 个没有采样方向命中。录包无法恢复未记录的激光束。

以两侧都有回波的连续零回波区间为事件。每侧在紧邻的连续有回波段内取最近的实测 ID，最多查 3 帧。下表要求区间内每一帧都存在被挡的光束。长遮挡至少 8 个零回波帧。共同跟踪列限定旧版与新版在遮挡前均已匹配，避免起跟改善掩盖保号能力。

| 森林 | 重现后检出 | 前后同 ID | 共同跟踪中同 ID | 长遮挡同 ID | 共同跟踪的长遮挡同 ID |
|---|---:|---:|---:|---:|---:|
| 2301 | 40 → 85 / 153 | 24 → 48 / 153 | 24 → 26 / 43 | 0 → 2 / 26 | 0 → 0 / 9 |
| 92173 | 43 → 95 / 163 | 27 → 61 / 163 | 27 → 32 / 45 | 0 → 4 / 17 | 0 → 2 / 6 |

视频从 01:12 开始森林。01:54 进入第 8 场，箱体 #33 在 3.9 s 被跟踪，4.0–5.3 s 共 14 帧均被挡，5.4 s 以 16 束回波恢复 #33。截图此时旧版匹配一个，新版匹配三个。箱体显示 hold，圆柱预测偏离实际转向，说明保号后仍有运动估计误差。

![森林第八场重捕获](src/trajectory_predictor/results/recovery/forest.png)

![开阔场同帧](src/trajectory_predictor/results/recovery/arena.png)

### 预测与运行代价

ADE 为未来 12 步平均三维误差，FDE 为末步误差，单位米，仅对匹配样本计算。共同匹配只对照两路在同一帧都跟上的同一目标。全目标命中率以 2160 为分母，要求实测匹配且 1.2 s 预测误差 ≤ 0.5 m。

| 环境和种子 | 各自匹配 ADE / FDE | 共同匹配数 | 共同匹配 ADE / FDE | 全目标命中率 |
|---|---|---:|---|---:|
| 森林 2301 | .658 / 1.148 → .690 / 1.213 | 431 | .649 / 1.136 → .611 / 1.107 | 4.35% → 7.55% |
| 森林 92173 | .707 / 1.230 → .739 / 1.277 | 462 | .689 / 1.202 → .604 / 1.059 | 3.66% → 5.97% |
| 开阔 2301 | .421 / .851 → .423 / .856 | 1976 | .419 / .849 → .419 / .849 | 33.52% → 34.54% |
| 开阔 92173 | .476 / .961 → .481 / .971 | 1991 | .473 / .956 → .476 / .962 | 35.97% → 35.28% |

森林新增的间断观测让整体预测误差上升，原先也能跟踪的共同样本则有所改善。长遮挡后历史重建、少点目标的中心估计以及相邻物体的误关联仍需改进。当前没有不确定性输出或规划闭环验证，不宜把无目标输出当作可通行证据。

单独串行运行首场 60 帧，含同步和返回 CPU，不含 ROS、轨迹预测和冷启动。森林原版 CUDA 中位 2.08 ms，新版 CUDA 中位 / P95 为 8.76 / 9.86 ms，单线程 CPU 为 18.70 / 20.91 ms。开阔场新版 CUDA 为 13.24 / 14.41 ms，CPU 为 29.16 / 30.03 ms。CPU 和 CUDA 在两场的新版匹配数相同。对第一场每帧独立加入平移各轴 2 cm、偏航 0.3° 标准差的高斯扰动，森林原版匹配 / 误报由 50 / 0 变为 48 / 1，新版由 63 / 0 变为 64 / 2。开阔场均保持 168 / 0。扰动测试参与改进训练，独立场景仍需验证。ROS 基准每帧等待两条预测链路返回，分组并行运行，wait_ms 不代表实时调度或丢帧率。

## 使用和复现

容器 ros1_noetic 中从工作区根目录执行。沿用已构建的 ROS 消息和雷达仿真包。部署和随机仿真各自独立启动，随机仿真保留老版本默认值以兼容已有实验。

```bash
cd /root/ws/diff_core
source devel/setup.bash
roslaunch trajectory_predictor mobile.launch accumulate:=false imm:=false reidentify:=false device:=cuda python:=/root/yopo_train/bin/python
# 指定 learned:=false 回到原移动前端。仿真可另加 rviz:=true
roslaunch trajectory_predictor random_scene.launch flight:=true frontend:=cloud learned:=true environment:=forest seed:=2301 episodes:=12 device:=cuda python:=/root/yopo_train/bin/python report:=/tmp/recovery.json.gz
```

[入口](src/trajectory_predictor/launch/mobile.launch)默认接收 /cloud_registered 和 /Odometry，雷达本地坐标需指定 sensor_frame，并提供已去畸变扫描和正确雷达外参。[策略配置](src/trajectory_predictor/config/recovery.yaml)配合 [几何和跟踪配置](src/trajectory_predictor/config/cloud.yaml)使用。adaptive_range、search、occlusion 开关分别控制距离策略、弱点补充和遮挡关联策略。

完整复现默认使用已提交的模型。系统 Python 读取 rosbag 和绘图，CUDA 虚拟环境运行两路模型。字体路径应指向可读的中文字体。以下操作会更新 results/recovery 下的同名结果。

```bash
cd /root/ws/diff_core
source devel/setup.bash
cd src/Perdictor_ws/src/trajectory_predictor
export PYTHONPATH="$PWD/src:$PYTHONPATH" MPLBACKEND=Agg OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
out=$(mktemp -d)
bash analysis/run_recovery.sh "$out"
python3 analysis/recovery_metrics.py "$out"
python3 analysis/forest_occlusion.py "$out"
python3 analysis/flight_stress.py "$out/stress.npz" --prepare
/root/yopo_train/bin/python analysis/flight_stress.py "$out/stress.npz" --recovery
python3 analysis/recovery_plots.py --font /tmp/predict-zh.ttc
python3 analysis/flight_video.py --font /tmp/predict-zh.ttc --recovery --video
ffmpeg -ss 116 -i results/recovery/flight.mp4 -vf 'trim=end_frame=40,setpts=3*(PTS-STARTPTS),fps=10,tpad=stop_mode=clone:stop=4' -frames:v 120 -an -c:v libx264 -crf 16 -movflags +faststart -y results/recovery/return.mp4
python3 -m unittest discover tests
/root/yopo_train/bin/python -m unittest discover tests
rostest trajectory_predictor mobile.test device:=cuda python:=/root/yopo_train/bin/python
```

可选重新训练会覆盖权重和训练记录。重新训练后需重跑上述对照。GPU 计算和耗时可能随运行环境变化。

```bash
python3 analysis/train_patch.py "$out/bg.npz" --prepare
/root/yopo_train/bin/python analysis/train_patch.py "$out/bg.npz"
```
