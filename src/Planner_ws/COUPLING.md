# NUBS 联合能量 Hessian 与两次 Jump 回代

[轨迹算子](src/motion_planner/include/motion_planner/trajectory/energy_hessian.hpp) · [求解器](src/motion_planner/src/optimization/solver/preconditioner.hpp) · [算子精度与耗时](results/nubs/joint.csv) · [交替网格](results/backend/coupled_stress.csv) · [求解器逐例结果](results/backend/coupled.csv) · [森林仿真](README.md#森林仿真和-rviz)

**使用建议**　工程门槛下，缓存的 1/4 耦合比 Scalar 少 18.5% 的迭代，总耗时低 8.6%。Jump 仍是这批样本中整体最快的选择。五次森林原引导对耦合有明显收益，七次森林原引导则由 Jump 领先。保持离线默认 Scalar，森林预览默认 `coupled_quarter` 便于观察新算法。在线没有离线参照，工程门槛的加速不能直接外推为在线加速。

## 固定物理边界下的二阶导数

沿用[空间推导](CURVATURE.md)，次数 $p=2s-1$，维数 $d$，内点 $q$ 与自由控制点 $c$ 各有 $M-1$ 行，段时长 $h$ 有 $M$ 行。各轴共享插值矩阵 $A$。能量 $E=\int \|x^{(s)}\|^2dt$ 未乘权。内点梯度为相邻段最高阶导数的跳跃乘 $2(-1)^{s-1}$，其对 $c$ 的导数记作 $L$。时长梯度在第 $i$ 段左端取右极限，记 $x_j=x_i^{(j)}(0)$ 为物理导数，有

$$
g_{h_i}=-\|x_s\|^2+2\sum_{j=1}^{s-1}(-1)^{s-j+1}\langle x_j,x_{2s-j}\rangle .
$$

定义 $U=\partial_h q|_c$，$K=\partial_h g_q|_c$，$W=\partial_c g_h|_h$，$Z=\partial_h g_h|_c$。其中 $U,K$ 的形状均为 $d(M-1)\times M$。固定自由控制点时，夹持控制点仍随时长变化。忽略这项会破坏非零端速度下的对称性。

[局部微分](src/motion_planner/include/motion_planner/trajectory/detail/knot_jet.hpp)先做物理差商，再以 de Boor 递推取段左端值。对任一跨度 $b$ 和左跨度 $a$，差商的分母贡献为 $-y\,\delta b/b$，插值比例贡献为 $\delta(a/b)=(\delta a-(a/b)\delta b)/b$。每个跨度为连续时长之和，反向遍历三角表时用区间端点累加，再前缀求和。每段只存 $2p-1$ 个时长槽。K 使用相邻两段的最高阶行之差，短网格同时累积两端的夹持导数。

给定物理方向 $(u,v)$，解一次插值系统即可得到完整乘积

$$
z=A^{-1}(u-Uv),\qquad \nabla^2E\binom{u}{v}=\binom{Lz+Kv}{Wz+Zv}.
$$

因此 $H_{qq}=LA^{-1}=H$，$H_{qh}=K-HU$，$H_{hq}=WA^{-1}$，$H_{hh}=Z-WA^{-1}U$。固定内点的混合块与固定自由控制点的 K 有差别。`linearize` 只建立 U、K，`multiply` 和 `transpose` 分别做带状正乘与转置乘。`assemble` 另外保存插值因子以及 W、Z，`apply` 对同一快照可重复调用。这里计算物理变量的完整能量二阶导数，不含代价罚项。若要计算非线性坐标下的真实 Hessian，还需加上坐标二阶导数与梯度的收缩项。

## 正定的空间时间预条件

取空间权重 $w=w_E$，阻尼 $\lambda>0$。在同一线性化点构造

$$
B=wH+\lambda I,\quad C=w(K-HU),\quad N=wK+\lambda U,\quad P=B^{-1}C=B^{-1}N-U .
$$

设求解坐标到物理坐标的雅可比为 $S=\operatorname{diag}(S_q,S_h)$，$\beta=4\lambda\operatorname{mean}(S_{q,ii}^2)$，$D=\beta S_h^{-T} S_h^{-1}$。在物理坐标选取

$$
G=\begin{bmatrix}I&0\\ \eta P^T&I\end{bmatrix}
\begin{bmatrix}B&0\\0&D\end{bmatrix}
\begin{bmatrix}I&\eta P\\0&I\end{bmatrix}.
$$

合同分解保证正定。$\eta=1$ 且当步刷新时，混合块为精确的能量混合块。时间块取 $D+\eta^2 C^TB^{-1}C$，使 Schur 补为 D。完整能量 Hessian 可能有重分段零方向，预条件器没有直接求它的逆。活跃凸包代价继续参与真实目标、梯度和线搜索，本阶段未加入其局部二阶补偿。

令 $r=S^{-T}r_{\rm LBFGS}$。利用对称性消去 $P$，得到

$$
a=B^{-1}r_q,\qquad v=D^{-1}\left[r_h-\eta(N^Ta-U^Tr_q)\right],\qquad
u=a+\eta Uv-\eta B^{-1}Nv.
$$

将 $\beta S^{-1}(u,v)$ 交回 L-BFGS 双循环，沿用原割线缩放与弱 Wolfe 搜索。两次 $B^{-1}=A(wL+\lambda A)^{-1}$ 共用一个 $M-1$ 阶块追赶分解，该分解不同于插值分解。没有组装任何稠密交叉块。第二次求解失败保留首次有效的空间解，首次失败或最终方向未通过检查时退回标量。单段或能量权重为零时无需空间回代，零耦合退化为 Jump。

- `coupled` 在每次接受点按 $\eta=1$ 更新。`coupled_cached` 在任一时长相对冻结值变化超过 25% 或无量纲空间分量漂移超过 1 时重建。B、U、K 同步冻结，坐标雅可比随接受点更新。
- `coupled_quarter` 沿用缓存，取 $\eta=0.25$。这是在本批用例上试选的强度，尚未做独立地图泛化验证。
- 轻量构建为 $O(Mp^2d)$，完整构建为 $O(Mp^3d)$，带状存储为 $O(Mpd)$，另含局部三角表工作区。一次完整乘积或一次耦合逆作用为 $O(Mpd)$。固定次数和空间维数时均随段数线性增长。

## 数值稳定性与耗时

[轨迹回归](src/motion_planner/tests/trajectory/joint.cpp)覆盖三维、五次和七次、1 至 1024 段共 14 种长度，每种取均匀 1.25 s、随机 0.5 至 2 s、交替 0.1 与 16 s 网格，共 84 组。冻结自由控制点，独立重建提取矩阵与夹持边界，用中心差分检验 U 和 K。重新插值后的能量梯度中心差分检验联合乘积，步长 $10^{-5}$，时长方向按各段时长缩放。差分误差为最大元素差除以参考最大绝对元素和 1 中的较大值。另测双线性对称性、转置、单段空内点、快照隔离和全局多项式等总时长重分段零方向。

| 次数 | U 最大误差 | K 最大误差 | 乘积空间分量 | 乘积时间分量 | 对称性 | 转置 |
|---|---:|---:|---:|---:|---:|---:|
| 5 | 1.34e−9 | 4.12e−10 | 7.89e−10 | 2.16e−8 | 2.17e−12 | 1.54e−14 |
| 7 | 4.94e−9 | 6.46e−10 | 1.34e−9 | 1.90e−9 | 7.39e−13 | 1.61e−14 |

**短段修正**　仅按平均时长阻尼时，七次 8 段交替 0.1 与 16 s 的两个带方程分别通过，合成后的空间相对残差仍超过 1。能量尺度含 $h^{-p}$，两次回代的放大可叠加。对正强度耦合采用下列舍入预算估计，$\epsilon$ 为 double 机器精度

$$
\rho_{\rm eff}=\max\left(\rho,(\bar h/h_{\min})^p\sqrt{\epsilon/10^{-6}}\right),
\quad \lambda=w_{\rm attract}+2w\pi(\pi/\bar h)^p\rho_{\rm eff}.
$$

这是数值保护经验式，不能保证任意网格的条件数。极端比例时会削弱曲率信息。常规 Jump 保持原阻尼。[压力测试](src/motion_planner/tests/backend/coupled.hpp)用完整能量乘积重建 $Bu+\eta Cv$、$Dv+\eta C^Ta$，对输入物理载荷分别计算相对二范数残差。每种次数取 8、64、256、1024 段，最短 0.1 s，比例 1、4、16、40、160，强度 1。40 组均为正功，无回退，均满足 $10^{-9}$ 上限。

| 次数 | 空间最大残差 | 时间最大残差 | 最大对称误差 |
|---|---:|---:|---:|
| 5 | 4.78e−12 | 3.18e−13 | 1.69e−12 |
| 7 | 1.08e−10 | 2.79e−11 | 4.61e−12 |

随机网格的单次耗时，单位 μs。分别计量两种构建和已有完整快照上的一次乘积，均不含生成轨迹。每批重复 max(2, floor(512/M)) 次，取 9 批中位数。

| 次数 | 段数 | 仅 U、K | 完整构建 | 完整乘积 |
|---|---:|---:|---:|---:|
| 5 | 64 | 9.88 | 30.50 | 2.15 |
| 5 | 1024 | 160.25 | 492.10 | 33.58 |
| 7 | 64 | 14.89 | 56.63 | 2.30 |
| 7 | 1024 | 237.88 | 917.46 | 37.21 |

## 与 Scalar、Jump 和 real_planner 的同质量对照

[对照入口](src/motion_planner/tests/backend/convergence.cpp)沿用[已有协议](CURVATURE.md#同质量对照)。两种次数 × 单段、窄门、连续转折、平缓路径、63 段森林 × 原引导和折线重分配时间，共 20 组。每组方法使用相同的内点、端点与时长初值。Scalar 和 Jump 共 120 行的迭代、评价、代价、时长、能量和达标状态与[上一版](results/backend/metric.csv)一致。

1. 以每组 Scalar 自然停止的可行终点为参照。共同深度 2 的 Bézier 目标 J、总时长 T 和 jerk 或 snap 平方积分 E 必须分别通过门槛。工程允许上浮 5%、5%、10%，严格仅容忍 1e−9 相对误差。自然停止在原生退出后按工程门槛复评。参照选择有利于 Scalar。三项同时达标不要求逐点重合。
2. [原版适配](src/motion_planner/tests/backend/native_solver.hpp)链接 real_planner 的 bd85e25，使用 MINCO、原生时间映射、求解器和代价管理器，仅对齐时间、能量、走廊与 PVAJ 项。real_fast 观察原生凸包 FastLbfgs 首次达标时刻，未达标记录退出。real_kernel 使用上游弱 Wolfe 内核加共同目标回调，最多 200 步。real_dense 为原版每段 15 区间稠密积分自然停止。NUBS 预算 200 步、600 次评价，保留 32 对历史。上游预算与停止条件有差别，不能由单步耗时推断单个算子的效率。
3. 每行先预热一次，轮换顺序运行 21 次。计入实例化、重建、试探、时间拉伸和内部验证，排除共同预处理、I/O 和事后复评。下表累计 20 组，包括未达标的开销。耗时为各组 P50 或 P95 之和，单位 ms。构建仅指本地预条件因子构建次数。

| 协议 | 方法 | 达标 / 20 | 迭代 | 评价 | 构建 | ΣP50 | ΣP95 |
|---|---|---:|---:|---:|---:|---:|---:|
| 工程 | scalar | 20 | 767 | 1872 | 0 | 27.534 | 29.483 |
| 工程 | jump | 20 | 603 | 1581 | 52 | 22.830 | 24.515 |
| 工程 | coupled | 19 | 806 | 1730 | 792 | 40.116 | 43.053 |
| 工程 | coupled_cached | 19 | 807 | 1758 | 53 | 33.274 | 35.177 |
| 工程 | coupled_quarter | 20 | 625 | 1637 | 57 | 25.178 | 26.956 |
| 工程 | real_fast | 13 | 786 | 1761 | 0 | 70.521 | 73.659 |
| 工程 | real_kernel | 15 | 1577 | 3072 | 0 | 148.986 | 154.671 |
| 严格 | scalar | 20 | 1460 | 3251 | 0 | 46.196 | 48.605 |
| 严格 | jump | 19 | 1560 | 3495 | 56 | 48.493 | 51.289 |
| 严格 | coupled | 19 | 1686 | 3610 | 1655 | 66.607 | 69.514 |
| 严格 | coupled_cached | 19 | 1524 | 3340 | 56 | 52.981 | 55.806 |
| 严格 | coupled_quarter | 19 | 1475 | 3331 | 62 | 53.294 | 56.158 |
| 严格 | real_fast | 5 | 958 | 2115 | 0 | 78.687 | 83.589 |
| 严格 | real_kernel | 12 | 2146 | 4213 | 0 | 176.148 | 180.298 |
| 自然 | scalar | 20 | 1460 | 3251 | 0 | 53.562 | 56.755 |
| 自然 | jump | 19 | 1294 | 3072 | 54 | 53.914 | 57.055 |
| 自然 | coupled | 18 | 1376 | 3053 | 1345 | 74.382 | 76.845 |
| 自然 | coupled_cached | 18 | 1379 | 3186 | 56 | 61.623 | 64.457 |
| 自然 | coupled_quarter | 19 | 1407 | 3276 | 62 | 61.228 | 64.347 |
| 自然 | real_fast | 13 | 970 | 2143 | 0 | 79.871 | 83.207 |
| 自然 | real_dense | 11 | 929 | 2129 | 0 | 75.887 | 79.098 |

**只比较各行方法共同达标的样本**，单元格为累计步数 / 各组中位耗时之和（ms）。每行均含前三种方法，最后一列按行名追加指定的上游方法。不同样本数的行不能直接比较总耗时。

| 协议与方法 | 组数 | Scalar | Jump | 缓存 1/4 耦合 | 上游 |
|---|---:|---:|---:|---:|---:|
| 工程，本地三种 | 20 | 767 / 27.534 | 603 / 22.830 | 625 / 25.178 | — |
| 工程，含 Fast | 13 | 348 / 8.432 | 254 / 7.235 | 245 / 7.305 | 293 / 16.295 |
| 工程，含内核 | 15 | 471 / 11.890 | 333 / 9.734 | 319 / 9.802 | 577 / 36.413 |
| 严格，本地三种 | 18 | 1326 / 42.766 | 1250 / 38.344 | 1234 / 46.364 | — |
| 严格，含 Fast | 5 | 89 / 2.147 | 80 / 1.739 | 96 / 2.177 | 77 / 3.670 |
| 严格，含内核 | 12 | 767 / 17.371 | 665 / 16.834 | 677 / 18.106 | 785 / 39.915 |

**工程门槛按次数拆分**，下表为达标组数 / 总步数 / ΣP50（ms），每种次数包含全部 10 组。

| 次数 | Scalar | Jump | 缓存 1/4 耦合 | Fast | 上游内核 |
|---|---:|---:|---:|---:|---:|
| 5 | 10 / 371 / 12.126 | 10 / 342 / 11.910 | 10 / 365 / 12.131 | 6 / 384 / 27.639 | 8 / 772 / 57.683 |
| 7 | 10 / 396 / 15.408 | 10 / 261 / 10.920 | 10 / 260 / 13.047 | 7 / 402 / 42.882 | 7 / 805 / 91.302 |

- **收益来源**　全强度缓存将工程组的构建次数从 792 降至 53，少了约 6.84 ms，但仍有 1 组未通过。弱化混合补偿后降至 625 步。严格共同 18 组中，1/4 耦合比 Jump 少 16 步，额外回代、局部微分和转置乘抵消了迭代收益。以工程门槛的原引导森林为例，五次从 Jump 的 60 步 / 3.798 ms 降到 50 步 / 3.393 ms，七次同为 53 步却从 3.829 ms 增至 5.131 ms。
- **未达标原因**　七次 path_smooth 中两种全强度方法的 E 分别达到工程上限的 1.630、1.608 倍，J 和 T 均达标。严格门槛下，1/4 耦合漏掉五次 turns，J、T 分别为参照的 98.12%、97.19%，E 却达到 123.76%。Jump 漏掉七次 path_smooth。代价下降和硬约束通过均不能单独代表同等质量。
- **约束**　420 行的各自多项式均通过深度 10 的 Bernstein 连续硬约束检查，无预条件数值回退。另按每段 1024 等分采样，最大速度 2.5593 m/s、加速度 5.3001 m/s²、jerk 24.5281 m/s³，限值分别为 2.6、6、25，最小采样平面余量约 15.19 mm。采样峰值只用于量化，离线复核限于给定静态走廊与运动学。
- **仿真核验**　实时森林示例得到 4 段七次曲线，时长 2.198 s，18 步、38 次评价、2 次分解。录包处理至第 61 帧，观察到 PREVIEW、BLOCKED 与 UNVERIFIED，输入过期后回到 WAIT_INPUT 并清空候选。该实验仅验证在线建图与规划预览，未做飞控跟踪。启动和约束见[使用说明](README.md#森林仿真和-rviz)。

## 复现

Ryzen 7 9700X，计时绑定逻辑核 6，未隔离其他进程。轨迹与压力测试在宿主机 GCC 13.3 运行。以下命令从仓库根目录执行。

```bash
tests=src/Planner_ws/src/motion_planner/tests
cmake -S "$tests/trajectory" -B /tmp/nubs-curvature -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_CXX_FLAGS_RELEASE="-O3 -DNDEBUG -march=native"
cmake --build /tmp/nubs-curvature -j2
ctest --test-dir /tmp/nubs-curvature --output-on-failure
cmake -S "$tests/backend" -B /tmp/phase1-host -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/phase1-host -j3
ctest --test-dir /tmp/phase1-host --output-on-failure
for degree in 5 7
do
    taskset -c 6 /tmp/nubs-curvature/nubs_joint_$degree --timing > /tmp/joint-$degree.csv
    /tmp/phase1-host/backend_check_$degree --stress > /tmp/stress-$degree.csv
done
```

求解器测试在 ROS Noetic 容器内，GCC 9.4、Eigen 3.3.7。拼接同类两份 CSV 时保留首个表头。单独回放可将最后一项改为 `scalar`、`jump`、`coupled` 或 `coupled_cached`。

```bash
cd /root/ws/diff_core
source /opt/ros/noetic/setup.bash
tests=src/Planner_ws/src/motion_planner/tests/backend
cmake -S "$tests" -B /tmp/phase1-real -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_CXX_FLAGS_RELEASE="-O3 -DNDEBUG -march=native" \
    -DREAL_PLANNER_DIR=/root/ws/real_planner/src/General-Planner/src/Planner/general_planner
cmake --build /tmp/phase1-real -j3
(cd /tmp/phase1-real && ctest --output-on-failure)
for degree in 5 7
do
    taskset -c 6 /tmp/phase1-real/backend_convergence_$degree --coupled > /tmp/ph-coupled-$degree.csv
done
/tmp/phase1-real/planner_replay_7 "$tests/forest.txt" tree guide coupled_quarter > /tmp/forest-joint.csv
```
