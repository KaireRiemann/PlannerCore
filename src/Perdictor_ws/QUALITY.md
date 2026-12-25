# 移动雷达的质量感知物理残差预测

[汇总图](src/trajectory_predictor/results/quality/benchmark.png) · [144 秒全片](src/trajectory_predictor/results/quality/flight.mp4) · [稀疏预测慢放](src/trajectory_predictor/results/quality/detail.mp4) · [筛选得失慢放](src/trajectory_predictor/results/quality/screening.mp4) · [完整数据](src/trajectory_predictor/results/quality/benchmark.json) · [性能](src/trajectory_predictor/results/quality/latency.json)

沿用[上版稀疏检测和多假设重关联](SPARSE.md)。主对照的两批森林数据中，发布误报从 47 降到 34，减少 27.7%。共同命中的 1,793 个目标时刻，ADE 从 0.762 降至 0.478 m。1–6 回波命中从 189 降至 181。对漏检更敏感的应用可只开预测头，保留前端所有实测。

![双种子对比](src/trajectory_predictor/results/quality/benchmark.png)

## 从点云到发布

1. 移动点云按同戳里程计转换到世界系。原前端继续做多视角深度检查、时序点分类、运动补偿累积、几何拟合、IMM 和重关联，独立于建图 raycast。当前候选和[质量快照](src/trajectory_predictor/msg/ObservationQuality.msg)同戳同 ID。
2. [质量历史](src/trajectory_predictor/src/perdictor/core/evidence.py)保留最近 8 槽，每槽 36 维。包含入簇点数、强点比例、两个点级网络分数、匀速与制动后验概率、失联时长、遮挡恢复、几何拟合标志、滤波与 IMM 混合速度、六维跟踪状态协方差的对角标准差、观测与滤波中心差、点簇尺寸、视线、相对位置、相对时间和有效掩码。缺测保留空槽，实测间隔超过 0.5 s 截断旧位置。恢复原 ID 也遵守这一规则。未输入完整协方差矩阵、仿真身份或未来真值。
3. [物理先验](src/trajectory_predictor/src/perdictor/core/quality.py)按点级分数和位置方差加权拟合中心随时间的直线。遮挡恢复时降低观测权重。短基线的速度向 IMM 混合速度收缩，速度方差越大，先验越接近零。速度模长上限为 4 m/s，仅约束物理项。
4. QualityNet 有 20,317 个参数。36 维历史拼接 3 维物理拟合残差和 3 维速度后输入 GRU(42,48)。输出 12 个三维修正和 12 个 sigmoid 门值。每步预测为原实测中心加物理位移加门控修正。另两头估计当前匹配分数和逐步误差半径，两者训练时对共享编码停止梯度。
5. CenterNet 有 9,060 个参数。GRU(36,32) 估计当前中心偏差和点簇前景分数，修正模长最多 0.35 m。前景标签取模拟首交点中至少一半落入同一动态目标包围盒的近似归属，允许学习几何门外的困难正例。两个筛选分数都是加权分类的 logit，不能解释成真实存在概率。
6. [运行时](src/trajectory_predictor/src/perdictor/runtime/quality_stream.py)按同帧候选批量推理。筛选只影响发布和外推缓存。被拒的 ID 当帧不发布实测，也撤销旧外推。原始候选继续进入因果历史，与训练一致。中心校正仅作用于当前发布位置，未来绝对位置不重复平移，跟踪关联保持原样。

### 接口和开关

| 话题 | 用途 |
|---|---|
| `/cloud_tracker/targets` | 原始实测候选及对应质量，仍包含待筛的误报 |
| `/trajectory_predictor/accepted` | targets 输入模式下筛选、校正后的实测。质量字段描述原始测量 |
| `/trajectory_predictor/predictions` | 实测中心、12 步三维位置和 `radius90_m`，另有 `rejected_ids` 与短时缺测 `coasts` |

`mobile.launch` 默认 learned、accumulate、imm、adaptive 组合启用质量预测、筛选和校正。只换预测器加 `screen:=false refine:=false`。复现旧版加 `quality:=false screen:=false refine:=false`。纯中心输入没有质量字段时保持旧模式，旧预测半径数组为空。启用质量模式时拒绝错位或缺失的证据。消息 MD5 已变更，外部发布和订阅端需重编并重启。旧自定义消息包需转换或用原雷达和位姿重放。未改动规划器、建图或飞控订阅。

## 训练与不确定性

在 ros1_noetic 的 RTX 5070 Ti 上，用[真实前端生成训练输入](src/trajectory_predictor/analysis/quality_data.py)。训练种子 63017 共 108 场，含 72 场森林和 36 场开阔场。每四场一场加入 0.02 m 平移和 0.3° 偏航标准差的配准扰动。验证 63018 和校准 63019 各 24 场。背景和航线复用，跨场地同种子会复用随机运动参数。共 11,583 个训练候选，11,358 个几何匹配，11,389 个前景标签。真值只供生成回波、离线监督和打分使用。

[轨迹训练](src/trajectory_predictor/analysis/train_quality.py)和[中心训练](src/trajectory_predictor/analysis/train_center.py)均用 AdamW、75 轮余弦退火、批量 384。按验证 ADE 和前景中心距离分别选权重。轨迹损失为三维距离均值，正半径用 0.9 分位 pinball 损失。分类负样本权重分别为 18、45。门限按验证正例允许剔除的比例确定，整体和小簇分别取较保守的门限。具体曲线和门限见[轨迹记录](src/trajectory_predictor/results/quality/training.json)和[中心记录](src/trajectory_predictor/results/quality/center.json)。

每步半径用校准集的实际误差与网络半径之比的经验 90 分位缩放。按实际入簇点数 ≤6、7–30、>30 分组，并分别估计未筛和第一级筛后的尺度。最终中心校正及第二级筛选沿用第一级尺度。下表直接复核完整发布结果。评测分组用真值回波数，和入簇点数可能不同。

| 历史双种子中的匹配组 | 平均逐步覆盖 | 0.1 s | 1.2 s | 整条均落入 | 末步平均半径 |
|---|---:|---:|---:|---:|---:|
| 森林 | 89.19% | 80.94% | 90.94% | 71.94% | 1.585 m |
| 森林 1–6 回波 | 93.42% | 90.61% | 94.48% | 85.08% | 1.926 m |
| 开阔场 | 88.18% | 91.92% | 87.06% | 75.66% | 1.076 m |

森林首步存在欠覆盖，极稀疏组的球较宽。半径衡量已匹配目标的三维中心欧氏距离，不含实体外形、漏检风险和控制误差。它只提供边际经验统计，不能直接当作整段安全包络。无预测或被拒也不代表可通行。

## ROS 对照结果

[脚本](src/trajectory_predictor/analysis/run_quality.sh)执行 22 组 ROS 运行。主种子 2301 每场地五组动态消融和两组空场。原复核种子 92173 和新增留出种子 74961 每场地各两组动态对照。后者在权重和门限冻结后运行。18 组动态运行各 12 场，共 216 场次，包含同一输入的重复对照。

仍使用森林仿真包的移动雷达航线和开阔场平移、偏航。球、圆柱、箱体同时运动，包含横穿、连续变向、停顿折返和随机变速。每场 10 帧预热和 72 帧运动，10 Hz。前 60 个动态时刻各有 12 步未来真值，每组 2,160 个目标时刻。森林复用原往返扫描，未强制目标避开树木。新增种子仅检验随机轨迹变化，未验证不同林地或实机飞行。

[评估](src/trajectory_predictor/analysis/quality_metrics.py)核对设备、开关、点云 CRC、传感器轨迹、真值、候选集合、校正上界与半径。2301 的两路基线与上版归档的实测、预测、外推逐帧相等。只对当前有回波的真值做三维一对一匹配，逐轴门限为真值半尺寸加 0.125 m。误报为未匹配的实测候选次数，包括重复或偏心越界。缺测外推单列。ADE 为未来 12 步平均距离，FDE 为 1.2 s 末端距离，均只在实测匹配上计算。

| 场地和种子 | 实测匹配 / 有回波 | 1–6 回波命中 | 误报 | 当前中心误差 m | ADE m | FDE m |
|---|---:|---:|---:|---:|---:|---:|
| 森林 2301 | 852 → 846 / 1144 | 85 → 82 / 303 | 15 → 10 | .253 → .173 | .743 → .467 | 1.288 → .772 |
| 森林 92173 | 958 → 954 / 1245 | 104 → 99 / 314 | 32 → 24 | .237 → .179 | .784 → .490 | 1.357 → .806 |
| 森林 74961 | 890 → 886 / 1194 | 88 → 84 / 321 | 42 → 28 | .232 → .164 | .767 → .490 | 1.346 → .808 |
| 开阔场 2301 | 2011 → 2011 / 2027 | 31 → 31 / 45 | 0 → 0 | .045 → .034 | .422 → .270 | .855 → .528 |
| 开阔场 92173 | 2023 → 2024 / 2055 | 23 → 23 / 36 | 5 → 3 | .044 → .030 | .475 → .295 | .960 → .581 |
| 开阔场 74961 | 2075 → 2074 / 2092 | 30 → 30 / 46 | 0 → 0 | .045 → .030 | .447 → .276 | .912 → .539 |

历史两组森林共剔除 9 个原误报和 14 个原命中，校正与重新分配使匹配净增 4 个，最终相对基线减少 13 个误报和 10 个命中。1–6 回波组 ADE 从 0.917 降到 0.567 m。以全部 4,320 个真值时刻为分母，末步误差 ≤0.5 m 的比例从 6.06% 升至 16.57%，大量目标仍无预测。空场每场地 82 帧，两个方案均为零实测。

几何确认连续至少 8 帧零回波、两侧各 3 帧窗口检查同 ID。历史两组森林仍为 19/43，换号合计仍为 27 次。留出森林同 ID 恢复由 4/24 降至 3/24，遮挡前有实测的事件从 14 减至 13。留出森林共同命中 878 个，ADE 从 0.763 降到 0.485 m，逐步覆盖 87.42%。质量筛选仍可能损伤重现前后的观测，不能据此宣称身份恢复改善。

### 主种子森林消融

| 启用部分 | 匹配 | 误报 | ADE m | FDE m |
|---|---:|---:|---:|---:|
| 上版 | 852 | 15 | .743 | 1.288 |
| 仅质量预测 | 852 | 15 | .470 | .775 |
| 仅一级筛选 | 844 | 13 | .740 | 1.284 |
| 一级筛选和质量预测 | 844 | 13 | .467 | .771 |
| 再加中心校正和前景门限 | 846 | 10 | .467 | .772 |

仅换预测器已获得大部分误差收益。中心校正与第二级门限在此消融中同时切换。校正后改变了评测匹配集合，不能把最后两行 ADE 的差异归因于未来轨迹修正。

### 回放与时延

[完整视频](src/trajectory_predictor/results/quality/flight.mp4)为 2301 全部 1,440 个评估帧，先开阔场后森林。深色虚线是未来真值，绿圆是末步三维误差球的水平投影。森林第 3 场 5.7 s 的圆柱只有 5 束回波，见[预测慢放](src/trajectory_predictor/results/quality/detail.mp4)。第 5 场同一候选 #18 在 2.2 s 被误筛，4.7 s 全部零回波时正确拦截，分别对应[三倍慢放](src/trajectory_predictor/results/quality/screening.mp4)的 6.6 s 和 14.1 s。

![森林](src/trajectory_predictor/results/quality/forest.png)
![开阔场](src/trajectory_predictor/results/quality/arena.png)

[串行测速](src/trajectory_predictor/analysis/quality_latency.py)使用每个场地首场，校验扫描字节后剔除 10 帧静态预热，保留 60 帧动态数据和空目标帧。单线程 CPU，CUDA 路径分阶段同步，包含主机回传。未计 ROS 通信、仿真、录制和绘图，不能据此承诺实时截止时间。

| 场地 | 完整 CPU 中位 / P95 ms | 原 CUDA 中位 / P95 ms | 完整 CUDA 中位 / P95 ms | 完整 CUDA 预测段中位 / P95 ms |
|---|---:|---:|---:|---:|
| 森林 | 42.76 / 58.71 | 18.12 / 20.71 | 18.77 / 20.72 | 1.07 / 1.30 |
| 开阔场 | 39.85 / 48.68 | 19.93 / 26.74 | 20.14 / 22.79 | 1.19 / 1.43 |

点级网络、运动累积的张量计算、轨迹和中心网络使用 CUDA，几何搜索与关联保留 CPU。小批量下森林单独预测段 CPU 中位仅 0.72 ms，主要加速来自前端。

## 复现

进入 `docker exec -it ros1_noetic bash`。移动部署与批量评测分开运行。

```bash
cd /root/ws/diff_core
cmake --build build --target trajectory_predictor_generate_messages -j2
source devel/setup.bash
roslaunch trajectory_predictor mobile.launch device:=cuda python:=/root/yopo_train/bin/python
```

批量评测会更新 results/quality。中文字体可换成容器内其他可用字体。

```bash
cd /root/ws/diff_core
source devel/setup.bash
cd src/Perdictor_ws/src/trajectory_predictor
export PYTHONPATH="$PWD/src:$PWD/analysis:$PYTHONPATH" MPLBACKEND=Agg OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
out=$(mktemp -d)
bash analysis/run_quality.sh "$out"
python3 analysis/quality_metrics.py "$out"
python3 analysis/flight_stress.py "$out/stress.npz" --prepare
/root/yopo_train/bin/python analysis/quality_latency.py "$out/stress.npz"
python3 analysis/quality_plots.py --font /tmp/predict-zh.ttc
python3 analysis/flight_video.py --font /tmp/predict-zh.ttc --quality --video
for clip in "84 detail" "96 screening"; do
    read -r start name <<< "$clip"
    ffmpeg -ss "$start" -i results/quality/flight.mp4 -vf 'trim=end_frame=60,setpts=3*(PTS-STARTPTS),fps=10,tpad=stop_mode=clone:stop=4' -frames:v 180 -an -c:v libx264 -crf 16 -movflags +faststart -y "results/quality/$name.mp4"
done
python3 -m unittest discover tests
/root/yopo_train/bin/python -m unittest discover tests
rostest trajectory_predictor mobile.test device:=cuda python:=/root/yopo_train/bin/python
(cd /root/ws/diff_core/build && ctest -R 'trajectory_predictor|predictor_unit' --output-on-failure)
```

可选重新训练会更新两个权重及训练曲线，之后须重跑评测。沿用上一段的目录和环境。

```bash
python3 analysis/train_patch.py "$out/bg.npz" --prepare
for shard in 0 1 2 3; do
    /root/yopo_train/bin/python analysis/quality_data.py "$out/bg.npz" "$out/labeled" --workers 4 --shard "$shard" &
done
wait
/root/yopo_train/bin/python analysis/train_quality.py "$out/labeled"
/root/yopo_train/bin/python analysis/train_center.py "$out/labeled"
```
