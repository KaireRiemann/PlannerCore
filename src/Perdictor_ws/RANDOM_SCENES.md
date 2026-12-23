# ROS1 随机障碍物预测实验

[72 秒同步回放](src/trajectory_predictor/results/random/random_scene.mp4) · [全部预测记录](src/trajectory_predictor/results/random) · [分组统计](src/trajectory_predictor/results/random/metrics.json) · [场景入口](src/trajectory_predictor/launch/random_scene.launch)

![场景 04 的第 2.4 秒](src/trajectory_predictor/results/random/preview.png)

在 `ros1_noetic` 中运行两个独立的 `trajectory_predictor` 节点。准确中心分支只接收当前帧的真值 ID 和中心。点云分支只接收真正的 `boundary_mapping` 节点输出的同戳命中和穿越格。完整真值留给离线评估，未重训模型，也没有向地图或预测器传递未来位置。

视频以 10 Hz 展示所有 12 场中各 60 个可评时刻，每段 6 秒。黑色虚线是离线叠加的未来真值，绿线是准确中心输入的预测，橙线是点云跟踪后的预测，红叉为短时外推。图中展示 XY 投影，所有误差均按三维欧氏距离统计。灰点由相同的背景扫描和真值几何体重新求交，仅显示雷达上下 1.3 m 范围，逐帧校验了截获射线数。

## 启动和换场景

使用单独的 ROS master，避免与已经运行的建图节点同名。容器需要可用的 X11 才能显示 RViz。关闭 RViz 不影响后台实验，场景节点正常退出后 roslaunch 会停止本组节点。环境无显示器时去掉 `rviz:=true`。默认开阔场可独立运行，无需森林录包。

```bash
docker exec -it -w /root/ws/diff_core ros1_noetic bash
source /opt/ros/noetic/setup.bash
catkin_make -j4
source devel/setup.bash
export ROS_MASTER_URI=http://localhost:12025
roslaunch -p 12025 trajectory_predictor random_scene.launch \
    environment:=arena seed:=2301 episodes:=12 rviz:=true \
    device:=cuda python:=/root/yopo_train/bin/python
```

- 改为 `environment:=forest` 使用 [MARSIM 森林录包](../Planner_ws/FOREST_MAPPING.md) 的初始静止段，可通过 `bag:=` 覆盖路径。改 `seed` 生成其他参数、轨迹和随机速度指令。默认 2301，场次序号参与各自的随机流。
- 可选 `mode:=cv|direct|residual|adaptive` 中的一个。CPU 模式同时省略 `device` 和 `python`。离线逐帧等待默认尽快执行，开启 RViz 时默认按约 10 Hz 播放，`pace:=false` 可解除等待。每场先预热 10 帧，运动 72 帧，最后 12 帧提供未来标签。场次之间增加 2 s 时间戳间隔，超过两路短时缓存寿命。建图节点持续运行。
- RViz 中蓝色为当前实体，绿色为准确中心分支预测，橙色为点云分支预测，红色为缺测位置。在线展示不会发布未来真值。可查看 `/scene/cloud`、`/scene/odom`、`/scene/truth`、`/scene/markers`、`/trajectory_predictor/predictions` 和 `/oracle/trajectory_predictor/predictions`。
- 完整原始结果默认写入容器的 `/tmp/环境_模式.json.gz`，重复运行同名文件会被覆盖。可设置 `report:=/tmp/自定义文件.json.gz`。实验成功以场景节点的完成日志和记录文件为准。

## 实验设计和边界

[生成器](src/trajectory_predictor/src/perdictor/simulation/scene.py) 每场同时生成箱体、竖直圆柱和球体各一个。横截面半尺寸 0.28～0.43 m，箱体和圆柱半高 0.52～0.84 m。沿 X 轴分成 2.1、3.9、5.7 m 三个标称深度通道，允许少量纵深变化。这三个数字并非目标到雷达的欧氏距离。三种形状、四种运动与三个通道的 36 种组合各出现一次，每个环境 2,160 个目标时刻。两种环境复用同一批轨迹，不能算成两套独立真值。

| 运动 | 随机因素 |
|---|---|
| 匀速横穿 | 高度、纵深、方向和横穿距离 |
| 连续变向 | 横摆幅度、相位、频率、纵深和高度变化 |
| 停顿折返 | 制动和重启时刻，停顿期间三轴同时静止 |
| 随机变速 | 每 0.3～1.1 s 重抽横向期望速度，范围 ±2.6 m/s，加速度限幅 3.5 m/s²，靠近边界提前制动 |

[射线仿真](src/trajectory_predictor/src/perdictor/simulation/rays.py) 对每束光保留最近交点，同时处理物体间遮挡与背景遮挡。开阔场为 14 × 14 × 4 m 封闭房间，每帧 12,000 束理想全周射线，仰角 ±30°。森林循环使用前 10 帧已有的有效扫描，仅将相交且位于背景之前的回波截短。两场地的射线分布不同，差距不能全部归因于树木遮挡。森林属于点云注入压力测试，不做实体与树木的碰撞约束。未模拟自车运动、旋转形状、真实传感器漂移或动力学闭环。

每个环境四套模型分别运行真实 ROS 节点，共 8 次正式运行，每次 984 对观测与两路预测。评估脚本逐一核对真值和各算法的当前时间戳、两路输入 ID、中心和截获束数。每次仅一帧在途，结果不代表满负载时的丢帧情况。

## 精度与可用性

![四种预测模型与覆盖率](src/trajectory_predictor/results/random/benchmark.png)

[评估实现](src/trajectory_predictor/src/perdictor/simulation/evaluation.py) 首先使用当帧中心匹配。各轴允许误差为实体半尺寸加半个格宽 0.125 m。分配优先最大化可行匹配数量，然后最小化距离。预测终点不参与选择。误差统计包含启动阶段的保持位置和 CV。门内匹配只是几何近似，无法完全消除误关联。

| 输入 | CV ADE | Direct ADE | Residual ADE | Adaptive ADE | Adaptive 末端均值 | Adaptive 末端 P95 |
|---|---:|---:|---:|---:|---:|---:|
| 准确中心 | 0.452 | 0.373 | 0.362 | **0.349** | 0.761 | 1.867 |
| 开阔场点云 | 0.774 | **0.735** | 0.742 | 0.743 | 1.232 | 2.799 |
| 森林点云 | 0.872 | 0.862 | 0.861 | **0.859** | 1.403 | 3.405 |

单位为米。ADE 对未来 12 个时刻取平均，末端为 1.2 s。精度只对有当前匹配的记录计算。将准确中心分支也限定在同一批成功匹配样本时，开阔场和森林的 ADE 分别是 0.347 m 和 0.350 m。当前点云中心平均误差分别为 0.364 m 和 0.421 m。几何中心偏差、时间不连续和关联错误都会传递到速度及后续预测，尚未逐项分解因果贡献。

| 自适应模型 | 准确中心 | 开阔场点云 | 森林点云 |
|---|---:|---:|---:|
| 当前匹配 / 2,160 | 2,160 | 1,460 | 892 |
| 当前匹配率 | 100% | 67.6% | 41.3% |
| 至少 4 个有效历史观测 | 2,052 | 1,275 | 723 |
| 目标零回波时刻 | 不依赖回波 | 112 | 369 |
| 有回波但未匹配 | 不适用 | 588 | 899 |
| 未匹配到真值的额外候选 | 0 | 16 | 17 |
| 同一真值两次匹配间换 ID | 0 | 33 | 34 |
| 仅原 ID 外推在门内 | 0 | 229 | 211 |
| 0.3 s 平均误差 | 0.115 m | 0.455 m | 0.534 m |
| 0.6 s 平均误差 | 0.279 m | 0.667 m | 0.775 m |
| 0.3 s 全量成功率 | 99.8% | 45.3% | 21.7% |
| 0.6 s 全量成功率 | 79.5% | 28.2% | 13.8% |
| 1.2 s 全量成功率 | 45.5% | 10.8% | 4.7% |

全量成功率要求当前观测匹配且指定时刻误差不超过 0.5 m，分母固定为全部 2,160 个机会。0.5 m 是本次分析选择的比较阈值，没有对应的避障安全保证。缺测外推只给当前位置，不能替代预测，未计入该指标。目标零回波时，准确中心分支仍有理想输入。分组结果中的 `ready` 只统计已有四次有效观测的样本，`paired_oracle` 只取点云匹配时刻。

![运动方式对照](src/trajectory_predictor/results/random/motion.png)

在准确中心输入下，自适应模型对连续变向、停顿折返和随机变速的 ADE 分别为 0.317、0.466 和 0.525 m，低于 CV 的 0.580、0.610 和 0.606 m。匀速横穿则是 CV 领先，0.011 m 对 0.088 m。开阔场里直接回归略优于自适应，森林里自适应只略优于纯残差。完整评估主要受当前目标提取和中心估计限制。优先关注有回波但未匹配的样本，尤其远处小目标和停顿后重启的轨迹。一个种子内有大量重叠时间窗，无法据此推断跨场地泛化或安全可靠性。

## 复测全部方案

已编译并加载 Noetic 后，在容器中执行。每次输出到新的临时目录，避免覆盖仓库数据。

```bash
cd /root/ws/diff_core/src/Perdictor_ws/src/trajectory_predictor
export PYTHONPATH="$PWD/src:$PYTHONPATH" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export ROS_MASTER_URI=http://localhost:12025
out=$(mktemp -d)
for environment in arena forest; do
    for mode in cv direct residual adaptive; do
        roslaunch -p 12025 trajectory_predictor random_scene.launch environment:="$environment" \
            mode:="$mode" seed:=2301 episodes:=12 device:=cuda python:=/root/yopo_train/bin/python \
            report:="$out/${environment}_${mode}.json.gz"
    done
done
python3 analysis/scene_metrics.py "$out"
echo "$out/metrics.json"
```

仓库自带本次八份压缩记录和汇总。以下绘图命令读取仓库数据，需要系统 Python 的 matplotlib、可读取的中文字体、原始森林录包和 FFmpeg。输出写回 `results/random`。

```bash
export MPLBACKEND=Agg
python3 analysis/scene_summary.py --font /tmp/predict-zh.ttc
python3 analysis/scene_view.py --font /tmp/predict-zh.ttc --video
```
