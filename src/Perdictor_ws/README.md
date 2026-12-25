# Perdictor_ws · 轻量级三维目标轨迹预测

[质量感知物理残差预测和误差半径](QUALITY.md) · [森林对照与校准](src/trajectory_predictor/results/quality/benchmark.png) · [完整回放](src/trajectory_predictor/results/quality/flight.mp4) · [筛选得失慢放](src/trajectory_predictor/results/quality/screening.mp4)

[极稀疏检测、IMM 与长遮挡保号](SPARSE.md) · [双种子对照](src/trajectory_predictor/results/sparse/benchmark.png) · [144 秒完整视频](src/trajectory_predictor/results/sparse/flight.mp4) · [连续遮挡慢放](src/trajectory_predictor/results/sparse/return.mp4)

[上版森林时序检测与遮挡重捕获](RECOVERY.md) · [新旧前端 144 秒回放](src/trajectory_predictor/results/recovery/flight.mp4) · [遮挡恢复慢放](src/trajectory_predictor/results/recovery/return.mp4)

[移动无人机检测、预测网络与双场地飞行实测](FLIGHT.md) · [飞行版 ROS 入口](src/trajectory_predictor/launch/mobile.launch) · [144 秒同帧视频](src/trajectory_predictor/results/flight/flight.mp4)

[独立点云前端、跟踪对比和 144 秒视频](CLOUD_FRONTEND.md) · [固定视点部署入口](src/trajectory_predictor/launch/cloud.launch)

[随机障碍物 ROS 实验、视频和逐帧结果](RANDOM_SCENES.md) · [直接启动仿真](src/trajectory_predictor/launch/random_scene.launch)

[ROS 包](src/trajectory_predictor) · [网络与匀速拟合](src/trajectory_predictor/src/perdictor/core/model.py) · [训练评测](src/trajectory_predictor/scripts/benchmark.py) · [权重](src/trajectory_predictor/weights) · [逐步误差与延迟](src/trajectory_predictor/results)

**[自适应融合、连续跟踪和五张对照图](FUSION.md)** · [本轮逐帧数据](src/trajectory_predictor/results/fusion)

本目录按工作空间名称组织，沿用 diff_core 根目录的 catkin 构建。预测器独立运行，可以直接接收外部跟踪器的世界系目标，也可以从 [建图模块](../Planner_ws/MAPPING.md) 的观测话题提取候选。它不修改静态概率、SQLite、Frontier 或飞控。

**推荐用具有稳定 ID 的外部目标做轨迹预测。** 建图旁路提供实验性候选提取，尚有漏检、断轨和静态误候选。移动前端默认给出单条预测和逐步中心误差半径。外部纯中心输入仍提供单条点预测。两者都不能保证覆盖其他运动方向。无轨迹、消息过期、低速目标被过滤和遮挡都不能作为通行许可。

## 1. Noetic 中运行

宿主机进入现有容器，仓库挂载在 `/root/ws/diff_core`。

```bash
docker exec -it -w /root/ws/diff_core ros1_noetic bash
source /opt/ros/noetic/setup.bash
catkin_make -j4 -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
```

已在该容器验证两套 Python 环境。系统 Python 3.8 + PyTorch 2.4.1 CPU 对应 ROS 默认路径，`/root/yopo_train/bin/python` 为 Python 3.10 + PyTorch 2.11.0 CUDA 13.0，支持 RTX 5070 Ti。两者均能加载本目录中由 CUDA 训练的权重。未替换系统 Python。其他机器参见 [Python 依赖](src/trajectory_predictor/requirements.txt)，另需对应的 ROS 环境，使用 GPU 时须选择支持显卡架构的 PyTorch 构建。

### 使用建图观测

启动已有建图节点后，在同一 ROS master 另开终端加载上述环境。保留 `observation_frames > 0`，预测器的 `resolution` 必须等于建图粗格分辨率。以下命令选择残差网络并在 GPU 推理。

```bash
roslaunch trajectory_predictor predictor.launch device:=cuda python:=/root/yopo_train/bin/python
```

CPU 模式可直接执行 `roslaunch trajectory_predictor predictor.launch`。默认使用 `adaptive`。切换算法追加 `mode:=cv`、`mode:=direct` 或 `mode:=residual`。可通过 `weights` 覆盖匹配的本地可信权重文件。实际发布模式见每条轨迹的 `method`。权重缺失、时间步长与算法不符或设备不可用时拒绝启动。

- [节点入口](src/trajectory_predictor/scripts/predictor_node.py) 用相同帧末时间戳配对 `/boundary_mapping/observed_hit` 和 `/boundary_mapping/observed_clear`。两者为同一世界系下的去重格心。话题可用 `hits` 和 `clear` 重映射。单独的 `/occupied` 无法提供这些观测信息。
- [关联器](src/trajectory_predictor/src/perdictor/core/tracking.py) 要求起跟簇包含至少 3 个有效种子格，每格在最近 6 帧、最多 0.6 s 内有至少 3 帧合格穿越，并与相隔至少 0.2 s 的历史表面相距超过 1.5 格。最近 4 次真实观测拟合速度，先关联强簇，再用至少 2 格的弱簇恢复旧 ID。参数见 [tracking.yaml](src/trajectory_predictor/config/tracking.yaml)。
- 这套方法依赖此前能看到自由空间。在未知区域出现、紧贴墙面、目标过小、只看到部分表面或多目标交叉时可能漏掉、合并或交换 ID。关联速度门限仅用于匹配。没有推断障碍物物理速度上界或完整形状。

### 使用已跟踪目标

```bash
roslaunch trajectory_predictor predictor.launch input:=targets mode:=direct targets:=/tracked_targets
rostopic echo /trajectory_predictor/predictions
```

上面两条命令在不同终端执行。每次发送一条 [TargetArray](src/trajectory_predictor/msg/TargetArray.msg)，包括采样时间、默认 `world` 参考系和若干 `id + center`，坐标单位米，Z 轴按重力对齐。固定 ID 对应同一目标，空帧应发送空列表。重复 ID、非有限位置、错误参考系、重复或倒退时间拒收。重新定位、切换地图或回放倒退时重启预测器。

两种输入都输出 [PredictionArray](src/trajectory_predictor/msg/PredictionArray.msg)，话题为 `/trajectory_predictor/predictions`。消息头沿用采样时刻，`step` 是预测步长。每条 [Prediction](src/trajectory_predictor/msg/Prediction.msg) 含 ID、当前观测、方法、有效观测数及 12 个绝对三维点。第一个点在采样后 0.1 s，末点在 1.2 s。消费方须按原始采样时刻对齐执行时间，自行检查数据年龄和可行性。

本次消息增加 `coasts`，下游同名 ROS 消息须重新编译并重启。每个 [Coast](src/trajectory_predictor/msg/Coast.msg) 只含缺测 ID、最后观测时间和当前估计位置，不能计入检出。收到空观测帧时也会更新，输入消息完全停止时无新输出。

[在线处理](src/trajectory_predictor/src/perdictor/runtime/stream.py) 保留最近 8 帧的实际时间和缺测位。一次观测输出 `hold`，2～3 次输出 `cv`，默认从 4 次起使用所选模型。相邻有效观测相隔超过 0.5 s 重新累计。单条网络结果非有限时使用匀速解，推理异常记录错误并丢弃该批。网络训练针对约 10 Hz 数据，其他采样率应重新评测。首帧响应不等待凑满 8 帧。

## 2. 模型和训练

[Social GAN](https://github.com/agrimgupta92/sgan) 与 [CVPR 2018 论文](https://arxiv.org/abs/1803.10892) 提供轨迹数据组织、相对运动编码及 8 → 12 时刻评测的参考。结合 [匀速基线分析](https://arxiv.org/abs/1903.07933) 和 [Snapshot](https://arxiv.org/abs/2409.01971) 对紧凑历史的研究，本项目自行实现以下单目标模型。没有复制上游权重，也没有复现 GAN 或引入社会交互池化。

| 模式 | 输出公式 | 参数量 |
|---|---|---:|
| cv | 对有效位置和实际采样时间拟合三维直线，外推截距和速度 | 0 |
| direct | 最新观测 + GRU 输出的整段位移 | 10,548 |
| residual | 匀速轨迹 + GRU 输出的整段修正 | 10,548 |
| adaptive | 匀速轨迹 + 逐时刻权重 × 冻结 GRU 的修正 | 11,616 |

对每个历史点输入相对最新点的三维位置、三维拟合残差、三维拟合速度、相对秒数和有效位。无效位置及残差置零。两个网络都能看到拟合特征，区别仅在输出参考轨迹。单层 GRU 隐藏维度 48，线性头一次回归 12 × 3 个坐标。固定训练分区，Adam 学习率 0.003，批量 512，45 轮，按验证集 ADE 选取权重。门控阶段复制同种子选定的残差网络，只训练门控参数。测试前从磁盘重新加载。网络权重约 45～51 kB。

### 数据和复现

- [三维合成数据](src/trajectory_predictor/src/perdictor/training/samples.py) 按完整独立轨迹划分 18,000 / 3,000 / 3,000 个训练、验证、测试样本。匀速、转向、刹停、加速、反向和静止等量。历史间隔为 0.08～0.12 s，随机缺测和高斯噪声只加入历史，未来每 0.1 s 有真值。最新观测保证存在，历史至少两次有效。部分突变只在未来发生。
- [ETH 留出](src/trajectory_predictor/src/perdictor/io/pedestrians.py) 读取 Social GAN 压缩包的 `datasets/eth/{train,val,test}`，分别 30,307 / 5,422 / 364 个窗口。每条轨迹按人和文件独立切窗，步幅 1，帧号间隔严格为 10，时间步长 0.4 s。Z 补零，预测 4.8 s。允许单人，窗口重叠，未按场景要求至少两人。单条确定性输出，不能与论文的多样本最优指标直接比较。该权重不用于在线 10 Hz 推理。

数据链接来自 [Social GAN 下载脚本](https://github.com/agrimgupta92/sgan/blob/master/scripts/download_data.sh)，使用前遵守原数据集条款。原始数据未入库。本次已将压缩包放在容器 `/tmp/perdictor-sgan.zip`。如需重新获取，在宿主机执行以下命令。

```bash
curl -fL 'https://dl.dropboxusercontent.com/s/8n02xqv3l9q18r1/datasets.zip' -o /tmp/perdictor-sgan.zip
echo 'f62be0aaafd49ba2923954c398f2513419d2627911ce673ebc880127974d2c7f  /tmp/perdictor-sgan.zip' | sha256sum -c -
docker cp /tmp/perdictor-sgan.zip ros1_noetic:/tmp/perdictor-sgan.zip
```

在容器仓库根目录加载 Noetic 和 devel 后执行。CPU 复现可使用 `python3` 和 `--device cpu`。数据读入在主机侧完成，CUDA 模式将完整分区放到显存，拟合、训练、验证及误差计算均在 GPU 上进行。

```bash
cd /root/ws/diff_core/src/Perdictor_ws/src/trajectory_predictor
export PYTHONPATH="$PWD/src:$PYTHONPATH" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for seed in 1729 1730 1731; do
    /root/yopo_train/bin/python scripts/benchmark.py --device cuda --seed "$seed" --output "/tmp/traj-$seed"
    /root/yopo_train/bin/python scripts/benchmark.py --device cuda --seed "$seed" --output "/tmp/traj-$seed" --eth /tmp/perdictor-sgan.zip
done
```

## 3. 初版基准与本轮融合结果

以下为固定测试集上三次独立初始化的平均值。ADE 是所有时刻欧氏距离均值，FDE 是末时刻欧氏距离均值，P95 是各轮末时刻误差的 95 分位数再取均值。单位均为米。括号内为 ADE 跨种子的总体标准差。随机种子只改变初始化和洗牌，不能据此估计跨地点泛化误差。

| 数据 | 模式 | ADE | FDE | 末端 P95 |
|---|---|---:|---:|---:|
| 三维 1.2 s | cv | 0.7177 | 1.5126 | 4.867 |
| | direct | 0.4850 (0.0011) | 1.0158 | 2.952 |
| | residual | 0.4864 (0.0007) | 1.0224 | 2.967 |
| | fixed_half | 0.5651 (0.0011) | 1.1916 | 3.358 |
| | adaptive | 0.4822 (0.0009) | 1.0201 | 3.054 |
| ETH 4.8 s | cv | 1.1823 | 2.3816 | 6.404 |
| | direct | 1.0544 (0.0061) | 2.1366 | 5.588 |
| | residual | 1.0584 (0.0057) | 2.1965 | 5.891 |
| | fixed_half | 1.0207 (0.0045) | 2.1411 | 5.833 |
| | adaptive | 1.0582 (0.0055) | 2.1967 | 5.891 |

新增两组来自[完整五方案复测](src/trajectory_predictor/results/fusion)，固定各半只用于离线对照。

[合成首轮](src/trajectory_predictor/results/synthetic.json) · [第二轮](src/trajectory_predictor/results/synthetic_1730.json) · [第三轮](src/trajectory_predictor/results/synthetic_1731.json) · [ETH 首轮](src/trajectory_predictor/results/eth.json) · [第二轮](src/trajectory_predictor/results/eth_1730.json) · [第三轮](src/trajectory_predictor/results/eth_1731.json)

| 三维场景 ADE（米） | 匀速 | 转向 | 刹停 | 加速 | 反向 | 静止 |
|---|---:|---:|---:|---:|---:|---:|
| cv | 0.124 | 1.201 | 0.732 | 0.697 | 1.430 | 0.122 |
| direct | 0.392 | 0.513 | 0.477 | 0.574 | 0.893 | 0.060 |
| residual | 0.372 | 0.521 | 0.486 | 0.570 | 0.911 | 0.059 |
| adaptive | 0.311 | 0.528 | 0.499 | 0.562 | 0.932 | 0.062 |

相对纯匀速，直接回归和纯残差都降低了两套测试的平均误差，其中直接回归略好。残差模型在合成数据首个 0.1 s 的误差为 0.088 m，直接回归为 0.091 m。稳定直行时纯 CV 明显更好。训练中存在观测历史相似而未来突然改变方向的样本，单轨迹网络无法同时命中这些未来。当前默认 adaptive 在合成集平均误差最低，但末端 P95 高于纯残差，ETH 留出集上固定各半更优。随包提供固定种子 1729 的验证集最优权重，未按测试集挑选种子。

### 推理时间

种子 1729 的合成残差模型，Ryzen 7 9700X 单线程和 RTX 5070 Ti 均用同一 Python 3.10、PyTorch 2.11 环境和同一权重。预热 30 次，测量 300 次，单位 ms/批。包含主机输入到设备、物理拟合、特征校验、推理和返回主机的同步代价。未计 ROS 配对、候选提取、关联、首次初始化和规划耗时。

| 目标数 | CPU P50 | CPU P95 | GPU P50 | GPU P95 |
|---|---:|---:|---:|---:|
| 1 | 0.131 | 0.142 | 0.493 | 0.740 |
| 20 | 0.202 | 0.223 | 0.520 | 0.746 |

GPU 用于本次全部正式训练和批量评测。小批量在线推理默认选 CPU，可显式切换 CUDA。设备传输和多次同步可能抵消小模型的并行优势。

## 4. ROS 验证和已知限制

在容器里的仓库根目录执行以下命令。rostest 使用独立 ROS master，不需要另开定位或建图进程。

```bash
cd /root/ws/diff_core
source /opt/ros/noetic/setup.bash
source devel/setup.bash
(cd build && ctest --output-on-failure)
rostest trajectory_predictor mapping.test device:=cuda python:=/root/yopo_train/bin/python
rostest trajectory_predictor forest.test device:=cuda python:=/root/yopo_train/bin/python \
    bag:="$PWD/src/Planner_ws/runs/forest/lidar3/forest.bag" report:=/tmp/predictor-forest.json
```

常规测试包含模型和状态单测、外部 ID 接入及真实 `mapping_node` 的受控横穿。最后一项为额外的 [森林回放](src/trajectory_predictor/tests/forest_check.py)，依赖 [Planner_ws 本地生成的 MID-360 仿真录包](../Planner_ws/FOREST_MAPPING.md)。先回放 61 帧静态森林，再用起步静止 10 帧循环，截断背景回波合成 [动态分析](../Planner_ws/DYNAMIC_OBSTACLES.md) 的三个箱体横穿，并新增 3、5、7 m 三段。当前共 199 次 ROS 输入输出，同戳逐帧等待，不能据此推断实时丢帧率。

本轮结果和复现步骤见[跟踪评测](FUSION.md)。以下保留三距离的旧版历史数据。

[初始旁路结果](src/trajectory_predictor/results/forest_before.json) · [加入背景表面复核后](src/trajectory_predictor/results/forest.json)

- 61 帧静态回放中，候选数按帧累计由 2,716 降至 4，有候选的帧由 58 降至 4。历史表面半径和时间间隔参考了这段回放。该场景参与开发，不能当作独立泛化测试。
- 匹配标准是当前候选中心落入真值箱体各轴外扩半个格宽的范围。只按当前帧选择最近中心，不能保证目标身份正确。2、4、6 m 各 13 帧分别匹配 9、8、7 帧，其中达到残差网络门限的分别为 6、3、4 帧。其余匹配使用 hold 或 CV。4 m 场景中存在断轨换 ID。报告保留未匹配帧及尚有未来真值时的 0.3 s 误差。
- 完整链路受静态结构、稀疏回波、遮挡和质心偏差限制。轨迹评测已给定目标身份，ROS 候选提取须另行验证。当前未覆盖真实机载硬件、实际动态点云真值、预测置信度校准和避障闭环。
