# 自适应预测与连续跟踪评测

[使用说明](README.md) · [算法](src/trajectory_predictor/src/perdictor/core) · [JSON 与完整图片](src/trajectory_predictor/results/fusion) · [绘图程序](src/trajectory_predictor/analysis/figures.py)

本轮在 `ros1_noetic` 中运行。轨迹网络、候选提取和身份关联分别评测。森林仿真回放中，新增的 8 帧匹配来自跟踪改动。换用门控网络只影响未来轨迹及其缺测插值。未把动态候选写入 Mapping 的静态概率、raycast、SQLite 或控制链路。

## 1　检测和连续性

[原版](src/trajectory_predictor/results/fusion/forest_old.json) 与 [新版](src/trajectory_predictor/results/fusion/forest_new.json) 均使用同一 MID-360 仿真包。61 帧静态段之后，每段先预热 10 帧，再以 2.5 m/s 横穿 13 帧。箱体为 0.4 × 0.5 × 1.7 m，Z 中心固定在 2 m。只截短与箱体相交的已有射线。每次完整回放共 199 帧，首尾两次采集的 398 个 hit/clear 数组逐一相等。采用逐帧等待，未测实时丢帧率。六段共享背景且参与开发，不能当作独立实机测试。

| X 深度 | 旧版匹配 | 新版匹配 | 仅外推且在门内 | 旧版 → 新版换 ID |
|---|---:|---:|---:|---:|
| 2 m | 9 | 10 | 0 | 0 → 0 |
| 3 m | 11 | 13 | 0 | 0 → 0 |
| 4 m | 8 | 12 | 1 | 1 → 0 |
| 5 m | 8 | 8 | 0 | 0 → 0 |
| 6 m | 7 | 8 | 0 | 0 → 0 |
| 7 m | 9 | 9 | 0 | 1 → 0 |
| 共 78 帧 | 52 | 60 | 1 | 2 → 0 |

![每帧和每个 ID](src/trajectory_predictor/results/fusion/timeline.png)

- **当前回波匹配**按世界系各轴误差不超过 0.325、0.375、0.975 m 的候选中最近者统计，不用未来真值选轨迹。匹配率 66.7% → 76.9%，未匹配 26 → 18 帧。原有 2、4、6 m 子集为 24/39 → 30/39。达到网络观测门限的匹配为 31 → 42 帧。静态段累计候选 4 → 0，新版静态段外推也为 0。
- **身份保持**比较同一横穿段相邻两次匹配的 ID，允许中间缺帧。4 m 旧版中断 5 帧后换号，新版仅缺第 4 帧并保留原号。7 m 仍连续缺 4 帧，首次只有单次命中，无法建立可靠速度，不发外推。第 5 帧在 0.5 s 边界重关联成功。保留 ID 不等于全程有输出。
- **信号限制**在 18 帧未匹配中，6 帧没有射线被箱体截断，另外 12 帧有截断但未匹配。4 m 第 4 帧只有一束被截短，外推误差为 0.572 m。这个位置在宽松的几何门内，只单列为估计。连同该帧共有 61/78 帧带门内位置。
- **位置代价**全部匹配的平均三维中心误差 0.263 → 0.317 m。仅比较共同的 52 帧，新版为 0.310 m，X/Y/Z 平均绝对误差分别由 0.093/0.091/0.201 变为 0.088/0.069/0.265 m。弱支持簇与部分可见表面的质心会偏向有回波处。新增 8 帧的平均三维误差为 0.367 m。当前没有目标完整形状估计。

![真实输入的仿真格心投影](src/trajectory_predictor/results/fusion/returns.png)

## 2　关联与短时失联策略

[关联器](src/trajectory_predictor/src/perdictor/core/tracking.py) 在历史自由票和背景表面复核后提取三维 26 连通簇。起跟所需独立穿越帧数从 2 增至 3。所有当前命中都会进入背景缓存，减少静态误检反复续跟。预测位置一个体素对角线内的命中即使穿越票过期也可参与续跟，旧表面同格命中仍被排除。强簇至少有 3 个远离旧表面、票数合格的种子。弱簇至少有 2 格，只参与第二轮剩余 ID 分配。

最近 4 次真实中心按实际时间做最小二乘速度拟合，限速 4 m/s。匈牙利分配优先满足可行匹配数量，再最小化预测位置距离。距末次实测的硬上限是格对角线长度与速度上限乘经过时间之和。该速度仅用于关联。近距离目标合并成同一簇、长期停车被背景吸收、误关联和短轨迹速度不稳仍可能出现。

[预测流](src/trajectory_predictor/src/perdictor/runtime/stream.py) 对 1 次观测保持位置，2～3 次使用匀速，4 次起默认启用自适应模型。至少两次真实观测才可进入缺测外推。根据末次预测的采样时间线，从最后实测点至未来点线性插值。只处理到达的同步帧，最长 0.5 s，不刷新最后实测时间，不累加观测数，不写回关联器或 GRU。输入完全中断时不会发布新帧。下游需按原始时间判断过期。消息增加 [coasts](src/trajectory_predictor/msg/Coast.msg)，ROS1 MD5 改变，需要重编译并重启订阅端。

![间断、偏差和关联对照](src/trajectory_predictor/results/fusion/continuity.png)

[双目标测试](src/trajectory_predictor/analysis/crossing.py) 直接调用两版 assign。输入为分开的三维中心，顺序随机，两目标沿相反方向以 1～3 m/s 匀速通过。横向间距均匀取 0～0.5 m，各轴高斯噪声标准差 0.05 m。交会前后各有六次观测，缺测间隔均在旧版 0.4 s 关联期限内。每种间隔复用同一随机流。缺帧越多时交会后首个可见帧的目标间距也可能越大。该受控试验只测分配，不覆盖点云合并或突然转向。

| 交会时缺帧 | 旧版全程无换号 / 200 | 新版全程无换号 / 200 | 两目标累计 ID 变化，旧 → 新 |
|---|---:|---:|---:|
| 0 | 122 | 195 | 158 → 20 |
| 1 | 55 | 200 | 290 → 0 |
| 2 | 8 | 200 | 384 → 0 |
| 3 | 1 | 200 | 398 → 0 |

## 3　预测对照

[网络](src/trajectory_predictor/src/perdictor/core/model.py) 对每个未来时刻 k 输出一个三轴共享权重，预测为 `CV(k) + w(k) × GRU修正(k)`。门控读取拟合残差模长、历史有效位、速度、各步修正模长、二次时间偏离的一致性和观测跨度。单层 24 维 SiLU 隐层接 12 个 sigmoid 输出。训练时冻结同种子验证集选出的 GRU，只增加 1,068 个可训练参数，总计 11,616 个。未引入未来运动类别标签。权重是混合系数，不具备置信度或占据概率含义。

| 森林 0.3 s 后的三维欧氏误差 | 可评帧 | 全部均值 m | 全部 P95 m | 共同 35 帧均值 m |
|---|---:|---:|---:|---:|
| 旧跟踪 + 残差 | 35 | 0.5234 | 0.8738 | 0.5234 |
| 新跟踪 + 匀速 | 42 | 0.4729 | 0.7689 | 0.4794 |
| 新跟踪 + 直接回归 | 42 | 0.4933 | 0.7849 | 0.4958 |
| 新跟踪 + 残差 | 42 | 0.4777 | 0.7761 | 0.4847 |
| 新跟踪 + 自适应 | 42 | 0.4709 | 0.7758 | 0.4770 |

仅评估当前有匹配且还剩至少 3 帧真值的样本，含启动时的 hold 和 CV，不填补缺测。共同帧中跟踪更新降低了约 3.87 cm，继续加入门控降低约 0.77 cm。与新跟踪 + CV 相差仅约 2.4 mm。样本少且重叠，不能据此声称显著领先。

![分场景权重和误差](src/trajectory_predictor/results/fusion/fusion.png)

[完整 ADE、FDE、P95 表与训练命令](README.md) 使用 1729、1730、1731 三个种子，固定分区，CUDA 训练和批量评估。合成集每类 500 个测试样本，ETH 364 个重叠窗口，分别预测 1.2 s 和 4.8 s，权重分开训练。固定各半为同一残差修正乘 0.5。

- 合成 ADE 由纯残差的 0.4864 m 降至 0.4822 m。直行由 0.3723 降至 0.3107 m，仍落后于匀速的 0.1244 m。转弯首步平均残差权重约 0.86，直行首步约 0.43。转弯、制动、反向和静止 ADE 均略差于纯残差。末端 P95 从 2.967 增至 3.054 m。
- ETH 的门控倾向完整残差，ADE 1.0582 m 接近纯残差 1.0584 m，固定各半为 1.0207 m。单轨迹模型面对未来才发生的转向或掉头仍可能严重偏离。示例按每组自适应 ADE 排序取上中位，不按改善幅度挑图。

![六种合成运动的 XY 投影](src/trajectory_predictor/results/fusion/examples.png)

## 4　耗时与复现

Ryzen 7 9700X 单线程与 RTX 5070 Ti，三次种子各预热 30 次、计时 300 次。下表为各轮百分位数的均值，单位 ms/批。含主机传输和编码，不含 ROS、建图、聚类、关联及调度。GPU 用于训练、批量评测和本轮 ROS 对照，小批量在线推理仍默认 CPU。

| 模型与批量 | CPU P50 / P95 / P99 | CUDA P50 / P95 / P99 |
|---|---:|---:|
| 残差 × 1 | 0.132 / 0.137 / 0.151 | 0.490 / 0.736 / 1.049 |
| 融合 × 1 | 0.194 / 0.208 / 0.240 | 0.775 / 1.007 / 1.350 |
| 残差 × 20 | 0.201 / 0.209 / 0.231 | 0.511 / 0.696 / 0.954 |
| 融合 × 20 | 0.271 / 0.292 / 0.334 | 0.812 / 1.140 / 1.407 |

按 README 构建并加载环境。在容器内复测当前四种在线模式。旧版记录以 `802f5c5` 的运行算法和扩展过距离及日志字段的回放脚本生成，作为固定对照保存在 results/fusion。绘图默认使用仓库中的评测记录和六帧格心快照。可用 `--capture` 指定本轮完整归档重新提取格心。

```bash
cd /root/ws/diff_core/src/Perdictor_ws/src/trajectory_predictor
export PYTHONPATH="$PWD/src:$PYTHONPATH" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for mode in cv direct residual adaptive; do
    rostest trajectory_predictor forest.test mode:="$mode" device:=cuda python:=/root/yopo_train/bin/python \
        bag:="$PWD/../../../Mapping_ws/runs/forest/lidar3/forest.bag" report:="/tmp/forest-$mode.json" \
        capture:="/tmp/returns-$mode.npz"
done
python3 analysis/crossing.py > /tmp/crossing-new.json
# 旧版纯核可由宿主机 git archive 导出至容器独立目录，将该目录置于 PYTHONPATH 首位。
PYTHONPATH=/tmp/predictor-802f5c5:$PYTHONPATH python3 analysis/crossing.py > /tmp/crossing-old.json
# 需要 matplotlib 和支持中文的字体，字体路径可替换。
MPLBACKEND=Agg /root/yopo_train/bin/python analysis/figures.py --font /tmp/predict-zh.ttc
```
