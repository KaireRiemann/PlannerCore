# NUBS 轨迹核与五次、七次回归

[轨迹入口](src/motion_planner/include/motion_planner/trajectory/nubs_trajectory.hpp)和[最小导数能量](src/motion_planner/include/motion_planner/trajectory/minimum_energy.hpp)为 C++17 header-only 实现，依赖 Eigen。catkin 导出头文件目录，独立项目也可直接加入 `src/motion_planner/include`。运行时无需 ROS、地图、优化器或原版工作空间。普通 ROS 入口保持直线预览，[森林仿真](README.md#森林仿真和-rviz)使用七次轨迹。

[空间能量 Hessian 与 L-BFGS 实测](CURVATURE.md)给出跳跃法、Gram 法、数值回退和同质量对照。离线回放保留标量默认值，追加 `guide jump` 或 `guide gram` 可启用空间预条件。

[时空能量 Hessian 与两次 Jump 回代](COUPLING.md)给出 U、K 的局部解析微分、完整 Hessian 向量积、短段压力测试和同质量计时。离线追加 `guide coupled_quarter` 可复现森林仿真使用的缓存 1/4 耦合模式。

## 输入与输出

`motion_planner::trajectory::NUBSTrajectory<Dim, Degree>` 要求维度 Dim 为正整数，次数 p=Degree 为正奇数。编译期由次数确定能量导数阶 s=(p+1)/2，类中记为 `derivative_order`。三维五次与七次分别写作 `NUBSTrajectory<3, 5>` 和 `NUBSTrajectory<3, 7>`。原版 `BlockTrajectory<S>` 的参数则是 s=(p+1)/2。

| 接口 | 约定 |
|---|---|
| `generate(points, head, tail, durations_s)` | M 个正时长，单位秒。内点矩阵 (M−1)×Dim，行按时间升序。两端均使用 Dim×s 的 `Endpoint` 矩阵，列从位置开始按物理导数阶递增至 s−1 阶 |
| `controls()`、`reducedRows()` | M+p 个控制点按行排列，实际分解 M−1 个标量方程。单段时内点矩阵保留 Dim 列 |
| `normalizedCoefficients()` | 各段 (p+1)×Dim 矩阵，行为归一化时间 u 的升幂系数，u=(t−tᵢ)/hᵢ |
| `evaluate(piece, phase, derivative)` | 零起段号、闭区间 [0,1] 内的 u、0 至 p 阶物理时间导数。在结点处由段号选择左右极限 |
| `addSampleGradient(piece, phase, derivative, seed, partials, direct)` | 固定 u，向系数偏导和直接时长偏导累加一项状态偏导。初始化时用零矩阵块和零向量，求积权重、移动采样点或绝对时间依赖由调用方另计 |
| `backward(partials, direct, gradient)` | 系数偏导与升幂系数同形，direct 为固定系数下的 M 个独立时长偏导。输出 `Gradient` 的 `points`、`head`、`tail`、`durations` 与对应输入同形 |
| `minimumEnergy(trajectory, gradient)` | 奇数次 p=2s−1 的 s 阶导数平方积分和全部输入偏导。五次对应 jerk，七次对应 snap。此函数覆盖输出，组合其他代价时另行加权求和 |

同一实例生成和反传串行调用，成功生成后可并发只读采样。返回的只读引用在下一次生成时失效。输入形状不符、时间累加不推进、分解失败或计算溢出会抛异常。生成失败后不可继续读取旧轨迹。

## 最优性与唯一性

给定严格递增的结点时刻、内点位置和两端零至 s−1 阶物理导数，目标为

$$
J[x]=\int_{t_0}^{t_M}\|x^{(s)}(t)\|^2\,dt .
$$

在段内取紧支撑变分，分部积分 s 次得到 $x^{(2s)}=0$。因此每段多项式的次数至多为 $2s-1$，这里统一用 **p=2s−1** 的奇数次样条空间表示。特殊数据可令最高次项为零。内点位置固定，允许一至 s−1 阶导数自由变化，结点两侧的边界项相消要求 s 至 2s−2 阶导数连续，结合可行曲线已有的连续性得到 $C^{2s-2}$。

若两个可行解均最优，由平方范数的严格凸性，它们的 s 阶导数必然相同。两者之差是至多 s−1 次的全局多项式，起点零至 s−1 阶导数又全部为零，故差恒为零。唯一性来自目标与约束共同消除了零空间。偶数次配合不对称端点条件也可能唯一插值，但改变了这里的边界条件，构造时直接拒绝。

## 消元、块追赶和梯度

1. 开放夹持两端各重复 p+1 次，内结点单重，连续至 p−1 阶。两端各有 s 个已知条件。五次两端固定位置、速度、加速度，七次两端再固定 jerk。
2. [端点变换](src/motion_planner/include/motion_planner/trajectory/detail/boundary.hpp)用有符号结点距离的初等对称多项式除以下降阶乘，直接构造 2s 个已知控制点。[局部提取](src/motion_planner/include/motion_planner/trajectory/detail/extraction.hpp)递推得到各段矩阵 Eᵢ，归一化系数为 Eᵢ 乘局部控制点。取内结点右段的常数行，将已知两端移至右侧，保留 M+p−2s=M−1 个未知控制点。
3. 标量上下半带宽均为 s−1。[块追赶](src/motion_planner/include/motion_planner/trajectory/detail/block_thomas.hpp)按半带宽分块，最小块宽为一。五次块宽 2、七次块宽 3。末块补独立单位行，不读写端点。块 LDU 分解供全部轴及转置系统复用。完全相同的网格复用分解，等距网格按单位时长建表，可复用到相同段数的另一等距尺度。
4. 对归一化系数偏导 Gᵢ 累加 EᵢᵀGᵢ，解 Aᵀλ=∂J/∂C内。λ 即内点梯度，消去已知列的贡献后通过端点变换的转置得到两端梯度。[时间反传](src/motion_planner/include/motion_planner/trajectory/detail/interface_motion.hpp)沿共享窗口双向累积结点移动速度，组合归一化幂次缩放、界面移动、尾端导数和直接时长项。等距输入仍输出 M 个独立偏导。若 hᵢ=ρᵢT 且比例固定，总时长梯度为 ρ 与段时长梯度的内积。
5. 对固定维度和次数，生成、反传和存储均随 M 线性增长。块宽 B 时，分解约 O(MB²)，多轴回代约 O(MB·Dim)。未构造全局稠密雅可比。高次数会增加模板实例大小和幂基条件数，极端时间比例下需复核数值误差。

## 2026-12-23 数值回归

原版来自相邻工作空间 `NUBSTrajectory_ws/src/nubs_planner/third_party/nubs`，快照 0618b01，KaireRiemann，[MIT 声明](src/motion_planner/include/motion_planner/trajectory/LICENSE)。对照原版三维专用块核 `BlockTrajectory<S>` 和通用核 `NUBSTrajectoryT<3,S>`，S 分别取 3 和 4。双方共享随机输入、非零端点导数、代价种子和编译选项。

误差为最大元素绝对差除以 max(1, 参照最大元素绝对值)。系数逐段、状态逐采样点逐阶、梯度按输入组计算，再取最大值。数值接近零时按绝对误差计。固定种子为 20261223 加段数。

### 独立检查

[28 组原始数据](results/nubs/independent.csv)覆盖 M=1、2、3、4、5、8、13 的等距与随机网格。使用 long double 分段幂基全约束稠密系统作为独立解。对每个内点分量、两端所有导数分量和每个时长逐一做四阶中心差分，步长为机器精度的五次方根乘 max(1, 变量绝对值)。

| 次数 | 稠密解系数 | 结点连续性 | 系数及显式时间梯度 | 采样代价梯度 | 能量梯度 |
|---|---:|---:|---:|---:|---:|
| 5 | 7.02e−16 | 2.05e−14 | 2.51e−11 | 6.15e−10 | 1.22e−10 |
| 7 | 1.49e−15 | 5.46e−14 | 4.76e−11 | 7.94e−10 | 7.71e−10 |

系数、连续性、差分误差门限分别为 1e−11、1e−10、1e−7。另检查非法输入、未生成调用、生成失败后读取、反传尺寸和采样越界。Noetic 工作空间 15/15 通过，独立 Release 含原版对照 4/4 通过，ASan 与 UBSan 同时启用的独立回归 2/2 通过。

### 原版对照

[180 条对照记录](results/nubs/comparison.csv)覆盖 1 至 1024 段的 15 种长度。常规网格为等距 1.25 秒或在 [0.5,2] 秒内随机采样。压力网格交替使用 0.1 和 16 秒，多段时原版块核自动回退至通用核，CSV 的 fallback 列标记该路径。新核始终走块追赶。常规门限 1e−9，压力门限 1e−6。

| 次数与网格 | 原版基线 | 系数 | 内点梯度 | 时长梯度 | 能量 | 能量内点梯度 | 能量时长梯度 |
|---|---|---:|---:|---:|---:|---:|---:|
| 五次常规 | 块 | 9.58e−16 | 4.12e−16 | 8.53e−14 | 1.94e−15 | 3.15e−16 | 7.68e−16 |
| 七次常规 | 块 | 1.16e−15 | 3.45e−16 | 2.11e−13 | 1.25e−15 | 5.71e−16 | 4.02e−16 |
| 五次常规 | 通用 | 2.26e−13 | 5.90e−14 | 9.06e−14 | 7.06e−15 | 6.34e−14 | 7.18e−14 |
| 七次常规 | 通用 | 2.84e−13 | 8.22e−14 | 7.57e−14 | 9.74e−15 | 6.46e−14 | 1.84e−13 |
| 五次压力 | 通用 | 3.75e−12 | 1.31e−13 | 5.27e−13 | 1.81e−13 | 1.12e−13 | 2.26e−13 |
| 七次压力 | 通用 | 7.42e−11 | 5.73e−14 | 2.15e−13 | 2.79e−13 | 1.62e−13 | 3.39e−13 |

通用核还公开了控制点和采样接口。每段在 u=0、0.25、0.5、0.75、1 对比位置至 s 阶物理导数以及采样偏导累加。常规网格的采样与累加最大误差为 1.43e−12，压力网格为 1.30e−8，后者出现在七次样条。块核缺失的公开接口在 CSV 留空。原版两条反传接口只输出内点与时间偏导，新核额外输出的端点偏导由独立差分验证。

## 单线程效率

[120 条计时记录](results/nubs/timing.csv)使用 Ryzen 7 9700X 的逻辑核 6、GCC 13.3、Eigen 3.4.0、`-O3 -DNDEBUG -march=native`。每批先预热，再计时 max(8,⌊4096/M⌋) 次，交替实现顺序，取九批次的单次平均耗时中位数。生成阶段包含系数提取。单独反传和能量阶段使用已生成轨迹。组合列直接测量生成加通用反传，不含能量、地图和 ROS。

| M=64，单位 μs | 新核五次 | 原版块五次 | 原版通用五次 | 新核七次 | 原版块七次 | 原版通用七次 |
|---|---:|---:|---:|---:|---:|---:|
| 变时长生成 | 4.007 | 3.665 | 10.854 | 6.276 | 6.256 | 17.451 |
| 通用反传 | 2.840 | 2.543 | 35.158 | 3.984 | 3.601 | 31.893 |
| 能量及梯度 | 0.467 | 0.629 | 1.278 | 0.667 | 0.804 | 2.265 |
| 变时长组合 | 6.914 | 6.239 | 45.918 | 10.296 | 9.886 | 49.606 |
| 固定非均匀组合 | 4.108 | 6.238 | 40.207 | 5.308 | 9.846 | 38.993 |
| 固定等距组合 | 4.121 | 3.493 | 40.278 | 5.307 | 4.818 | 38.847 |

每轮改变起点横坐标，变时长模式同时交替扰动第一段时长 0.1%。单段始终等距。64 段变时长组合相对原版通用核加速约 6.64 倍和 4.82 倍，相对原版块核耗时增加约 10.8% 和 4.1%。固定非均匀网格下复用分解，相对原版块核耗时减少约 34.1% 和 46.1%。等距情况下两边均可复用，原版块核较快。变时长组合从 64 到 1024 段的耗时分别由 6.91 增至 110.28 μs、10.30 增至 166.02 μs。计时取决于硬件、编译器及机器负载。

## 复现

在 diff_core 根目录执行。默认 catkin 测试只需本仓库。测试配置阶段会尝试[实例化四次轨迹](src/motion_planner/tests/trajectory/reject_even.cpp)，仅在编译器报出正奇数次数约束时通过。独立构建时指定原版头文件路径即可增加两个对照目标。

```bash
ref="$PWD/../NUBSTrajectory_ws/src/nubs_planner/third_party/nubs/include"
out=/tmp/planner-nubs
cmake -S src/Planner_ws/src/motion_planner/tests/trajectory -B "$out" \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS_RELEASE="-O3 -DNDEBUG -march=native" \
  -DNUBS_REFERENCE_INCLUDE="$ref"
cmake --build "$out" -j2
(cd "$out" && ctest --output-on-failure)
for degree in 5 7
do
    "$out/nubs_check_$degree" > "$out/independent_$degree.csv"
    "$out/nubs_compare_$degree" > "$out/comparison_$degree.csv"
    taskset -c 6 "$out/nubs_compare_$degree" --timing > "$out/timing_$degree.csv"
done
```

没有逻辑核 6 时选用允许的单核。精度门限由 [check.cpp](src/motion_planner/tests/trajectory/check.cpp) 和 [compare.cpp](src/motion_planner/tests/trajectory/compare.cpp) 执行，计时数据单独输出以避免系统负载影响功能回归。
