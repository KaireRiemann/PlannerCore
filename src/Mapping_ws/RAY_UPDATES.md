# 分层 Raycast 中的重复自由格更新

[分层遍历几何](HIERARCHICAL_RAYCAST.md) · [射线分派与方向分桶](src/boundary_mapping/mapping/local_probability_map/hierarchical_raycast.cpp) · [格内计数](src/boundary_mapping/mapping/local_probability_map/rolling_buffer.hpp) · [批量融合](src/boundary_mapping/mapping/local_probability_map/rolling_buffer.cpp) · [观测证据](src/boundary_mapping/mapping/observation_manager/observation_manager.hpp)

## 瓶颈和选择

同一射线的父格去重已经由分层遍历解决。这里处理的是同一帧内**不同射线**经过同一格。原有 `direct` 路径在帧末就已经按块融合概率，也会忽略概率下限上的 miss。重复的工作集中在每次穿越时访问旧概率、观测位图以及命中优先计数器。

保留所有输入射线及格内弦长判断。设双层命中和穿越事件数为 V，至少有一次直接观测的双层体素数为 U，活跃块数为 B。每帧仍有 O(V) 几何步进和临时计数。批处理将观测位图提交和旧概率分类移到 O(64B + U) 的扫描里。每块 64 个 64 位掩码，按置位枚举格索引。无需保存 V 条中间事件，也无需扫描整张局部地图或查询全局历史。

| `ray_updates` | 在分层几何上的处理 | 适用目的 |
|---|---|---|
| `direct` | 原先逐次记观测、逐次判断饱和、帧末融合 | 复现旧基线 |
| `block` | 逐格合并计数和证据，帧末检查饱和 | 默认双层策略 |
| `saturated` | 首访读取旧概率，饱和格已有有效穿越后直接返回 | 测试减少重复写入的收益 |
| `sorted` | 在 `saturated` 上增加原序命中预登记和方向分桶 | 测试空间局部性与排序成本 |

另可选 [`simd` 路径及其与 block 的四轮对照](SIMD_RAYCAST.md)，复用块内融合并采用 8 路双精度 DDA。下文四种模式的计时为原实验基线。

仅在 `fine_grid:=true hierarchical_raycast:=true` 时应用这些策略。单层和独立双层仍按原来的路径更新。没有更改观测长度阈值、逆传感器模型、窗口移动、历史准入和前沿提取。

## 1. 把重复越过同一格的事件合并

每个活跃块使用可复用的 `VoteTile`，对应 16³ 个 32 位暂存字、4096 个触及位和一个概率数组指针。替代逐次路径的活跃计数块。块指针按窗口相对块索引直接寻址。帧末只清理触及格和活跃块的指针，避免滑窗换入后复用旧证据。

| 位 | 语义 |
|---|---|
| 31 | 曾经有一次独立穿越达到该层长度阈值 |
| 30 | 曾经有正长度穿越 |
| 29 | 曾经有真实端点 |
| 28 | 提前检查时发现帧初概率已达自由下限 |
| 0–27 | 未命中时保存参与计算的 miss 次数，命中后保存稀疏命中记录下标 |

粗细两层单独按格计数。同一条射线在同一层每格最多一次，因此一帧最多支持 268,435,455 个输入点的紧凑计数。超过上限整帧回退 `direct`，不会截断计数。首次命中时存入观测样本和原始 log-odds。命中记录保存首次命中序号和真实命中次数。每次命中只增加一次计数，混合格仍保持两类证据。

每格帧末先提交观测，再使用帧初值 `L0` 更新概率。设 H 是命中次数，M 是穿越次数。

```text
H > 0                         L = clamp(L0 + H × hit)
H = 0 且 L0 已到自由下限       L = L0
其余被穿越的格                 L = clamp(L0 + M × miss)
```

默认 `block` 把饱和检查从每次 miss 推迟到每格一次，在 DDA 的高频路径上只修改暂存字。不会将重复射线简化为单张布尔票。例如初值 0，miss 为 −0.27，三条射线产生 −0.81。仅保留一票会得到 −0.27，按当前分类阈值会改变地图状态。

## 2. 保证饱和与混合格的观测正确

- `crossed` 取是否有正长度穿越，`qualified` 取每条射线自己的弦长判断的逻辑或。不同射线的短段不能相加。单条射线内部的父格弦长仍由分层遍历计算。
- `saturated` 和 `sorted` 在帧初已饱和时不累加 miss。尚未合格时继续判断每次弦长。第一次长穿越升级标记后，可以省略该格后续 miss 的长度判断和写回。所有真实 hit 仍走命中路径，概率能从下限恢复。
- 同帧同时存在 hit、短穿越和长穿越时，`hit/crossed/qualified` 都为真。`clearVote()` 仍为假。`before` 取更新前的分类，包括刚滑入的先验。先写入证据再跳过饱和概率融合。
- 即使完全饱和也不能直接跳过整块 DDA。后面的格可能尚未获得有效观测，射线也可能在该块中结束。关闭观测缓存时无需区分长短段，快速模式可在首次穿越后直接省去后续饱和写入。

## 3. 空间排序与首个回波

同一帧射线共用原点。取方向绝对值最大的轴和符号选出立方体的一个面，将另外两个轴除以主轴绝对值，在该面做 8 × 8 分桶。共 384 个方向桶。稳定计数排序使用每点 2 字节桶编号和 4 字节原始索引，外加 1536 字节桶游标。没有对原点云原地排序。

若直接重排输入点，落在同一体素内的首个真实端点可能改变，进而改变 `hits()` 的亚体素坐标及按需生成的遮挡见证。`sorted` 先按原序做裁剪与命中登记，再按方向遍历，每条射线的 DDA 仍只执行一次。预登记会额外做一次归一化和裁剪。每格保留原始首个命中序号，使 `counted` 仍统计原序中曾被接纳、后来又被命中覆盖的 miss。回调枚举活跃块的先后顺序可能变化，格内容及 `hits()` 的顺序保持一致。

## 4. 森林回放对照

[逐帧数据](results/ray_updates/frames.csv) · [汇总](results/ray_updates/summary.json) · [复现实验脚本](analysis/ray_updates_bench.py) · [合成差分测试](src/boundary_mapping/tests/ray_updates_check.cpp)

Ryzen 7 9700X、ROS Noetic 容器、Release。每组 MARSIM 森林录包 61 帧，4 种策略交替运行 3 轮，共 1,464 帧。盲区 0.2 m，量程 12 m，粗格 0.25 m，细格 0.125 m，4 帧观测，弦长比例 0.5。每行 183 帧，耗时单位 ms。

| 雷达 | 策略 | 双层射线 P50 | 双层融合 P50 | 局部建图 P50 | integrate P50 | integrate P95 | integrate P50 降幅 |
|---|---|---:|---:|---:|---:|---:|---:|
| MID-360 | direct | 5.256 | 0.100 | 5.404 | 6.288 | 7.174 | — |
| | **block** | **2.821** | 0.246 | **3.089** | **4.005** | **4.936** | **36.30%** |
| | saturated | 3.323 | 0.240 | 3.609 | 4.536 | 5.079 | 27.87% |
| | sorted | 3.659 | 0.242 | 3.907 | 4.896 | 5.470 | 22.14% |
| GENERAL_360 | direct | 45.222 | 0.141 | 45.344 | 47.234 | 50.004 | — |
| | **block** | **23.267** | 0.393 | **23.735** | **25.511** | **26.794** | **45.99%** |
| | saturated | 25.963 | 0.393 | 26.364 | 28.154 | 29.628 | 40.40% |
| | sorted | 29.159 | 0.386 | 29.535 | 31.430 | 33.190 | 33.46% |

`ray_ms` 包含排序与预登记。融合为 `fusion_ms + fine_ms`。局部建图另含窗口移动，`integrate` 再含同步历史提交。各列独立取分位数。SQLite 使用临时内存盘。解码、独立审计、延迟遮挡、ROS 发布与渲染均不在计时内。结果适用于本机和两组仿真轨迹，不能直接当作实飞机载吞吐量。

### 为什么选择 block

| 双层合计，每个录包一轮 | MID-360 | GENERAL_360 |
|---|---:|---:|
| 穿越次数，排除真实命中 | 23,597,874 | 265,962,788 |
| 帧内去重后穿越格数之和 | 2,633,052 | 5,663,345 |
| 每个穿越格平均射线数 | 8.96 | 46.96 |
| 可合并的重复穿越占比 | 88.84% | 97.87% |
| saturated 提前返回次数 | 16,516,520 | 217,294,810 |
| sorted 预登记和分桶 P50 | 0.484 ms | 3.737 ms |

1. `block` 把工作从 DDA 移到帧末，融合阶段略慢，整帧收益明显。两组雷达的射线 P50 分别降低 46.34% 和 48.55%。整帧 P95 分别降低 31.20% 和 46.41%。
2. `saturated` 省去了约 70.0% 和 81.7% 的穿越写回，但仍需看每个格的暂存字，首次读取旧概率，每次判断能否提前返回。两组实测里，直接在暂存字上更新、在帧末统一检查下限更快。未用硬件计数器单独归因缓存或分支开销。
3. `sorted` 扣除预登记与分桶后，剩余射线阶段 P50 为 3.185 / 25.413 ms，低于 `saturated` 的 3.323 / 25.963 ms。但算上准备成本后，整体没有净收益。若前端本身提供稳定的扫描线顺序或方向索引，可以再测免排序方案。没有采用按角度删点或合并射线。
4. 两层观测缓存容量在四种路径下相同。双层计数块、暂存指针、命中记录及排序数组的估计峰值，MID-360 三档 `direct / block / sorted` 为 1,101,136 / 1,148,728 / 1,200,274 字节，GENERAL_360 为 1,405,840 / 1,502,152 / 1,988,068 字节。`saturated` 与 `block` 相同。`scratch_bytes` 是主要缓冲区的容量合计，含复用池和排序暂存，不含所有管理开销，不代表 RSS。

### 正确性覆盖

- 四条路径对照[独立格平面求交审计](src/boundary_mapping/tests/forest_audit.hpp)，逐帧检查粗层 307,200 格、细层 110,592 格的浮点概率、直接观测及先前分类。核验历史分类、六向前沿、归档 SQLite 块与切片。两层访问、命中、实际计数和融合数与 `direct` 一致。
- 99 对合成扫描覆盖饱和后连续擦边、短转长、有效穿越后再命中、混合格、首个回波、遮挡见证、跨帧投票、观测关闭、弦长比例 0 和 1、65,540 条重复射线、随机打乱、跨窗往返与负坐标。宿主 Release、容器 Release、ASan/UBSan 均通过 5 项 CTest。
- ROS `forest_demo.launch` 开启双层后读取默认值 `block`，完整处理 61 帧，44 个历史块与旧归档一致。上述测试验证实现间的一致性，森林没有逐格地面真值。

## 5. 在容器中使用

```bash
cd /root/ws/diff_core
source /opt/ros/noetic/setup.bash
catkin_make -j3 -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
(cd build && ctest --output-on-failure -R '^(mapper|history|observation|hierarchical|ray_updates)_check$')
python3 -B src/Mapping_ws/analysis/ray_updates_bench.py "$(mktemp -d)/bench"
```

实时手动飞行时每次启动一种模式。`forest_live.launch` 可换为 `forest_demo.launch` 固定轨迹。追加 `lidar:=2` 使用 GENERAL_360。

```bash
roslaunch boundary_mapping forest_live.launch fine_grid:=true ray_updates:=block
# 结束后切回原分层实现
roslaunch boundary_mapping forest_live.launch fine_grid:=true ray_updates:=direct
```

在启动命令中把 `block` 替换为 `saturated` 或 `sorted` 即可切换。为复现早期实验，离线 `mapping_replay --hierarchical` 仍使用 `direct`，需追加 `--ray-updates=block` 等参数切换。节点日志的 `pass_cells` 是两层按格去重的穿越数，`fast_skips` 是满足提前返回条件的穿越数，`sort_ms` 已包含在 `rays_ms` 内。`direct` 未统计去重格数，日志和 CSV 中该项为 0，不能理解为没有穿越。
