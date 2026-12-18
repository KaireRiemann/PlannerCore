# 8 路 SIMD 分层 Raycast 与块内提交

[向量实现](src/boundary_mapping/mapping/local_probability_map/simd_raycast.cpp) · [运行时选择](src/boundary_mapping/mapping/local_probability_map/hierarchical_raycast.cpp) · [块内投票](RAY_UPDATES.md) · [分层几何](HIERARCHICAL_RAYCAST.md) · [逐帧数据](results/simd/frames.csv) · [汇总](results/simd/summary.json)

`ray_updates:=simd` 是可选的双层路径。粗格 0.25 m、细格 0.125 m，沿用粗细比 2∶1 和 16³ 块。ROS 默认继续使用 `block`。向量内核使用 x86-64 AVX-512F 双精度、BMI2 和 POPCNT。只对内核函数指定指令集，在程序运行时检查 CPU 能力。缺少支持、编译时关闭 SIMD 或在 ARM 平台上运行，会使用标量 `block`。单层和独立双层均保留原路径。

本文记录固定八路版本的原始基准。新增的 [动态补位实现及同机复测](SIMD_REFILL.md) 通过 `ray_updates:=simd_refill` 单独启用。

## 1. 计算和提交分开

```text
输入点 0..7  ── 原序归一化、裁剪、判定两层真实命中
                       ↓
     8 路细格 DDA  ── 父面事件驱动粗格更新
                       ↓
     8 路粗格 DDA  ── 收尾近场父格、继续远场
                       ↓
     每路私有轨迹  ── 两层各一段，只有正长度穿越
                       ↓
     按点 0..7 顺序提交，每条射线只在换块时解析 VoteTile
                       ↓
     复用 block 的帧末观测、概率融合、历史变化与前沿维护
```

并行处理的是射线的步进、面时间、越界、目标格和有效弦长判断。裁剪初始化和地图提交保持单写者。没有新增线程、锁、全局点云排序或按方向抽掉射线。

### 不同步数和尾包

每 8 个连续输入点组成一批，XYZ 的下一个格面时间、步长和正负方向分别按通道保存。细、粗层各有一组掩码和游标。每个通道独立取 `min(tx,ty,tz)`。写掩码要求通道活跃、弦长为正、当前格不是真实端点格。推进掩码还要求下一面早于裁剪终点。命中、出窗、量程耗尽的通道停止提交，最后一批未填满的通道从开始就关闭。

例如第一路只走 3 个细格，第八路走 30 个细格。第一路结束后不再增加轨迹长度，粗层位置保持到本批细步全部结束。随后各路从各自的粗层位置继续。盲区已经覆盖细窗的射线可直接参与粗层。当前不进行动态补位，因而短射线会等待本批长射线。以每次细步或粗层收尾步开始时的活跃通道数除以可用通道数，统计有效工作比例。这个指标不表示硬件执行单元占用率。

### 跨格、跨块和两层交界

1. 两条路径共享 [clip 与负坐标父索引](src/boundary_mapping/mapping/local_probability_map/ray_extent.hpp)。窗口按半开区间判定，恰在格面上沿负方向起步时先调整索引。裁剪点不会新增 hit。
2. 每轴格面时间采用双精度，按标量版的 `16 × ε × max(1, |t|)` 容差同时跨轴。经过棱或角时先合并整数坐标变化，再检查边界。没有把交点重新取整，也不在块面追加物理偏移。
3. 细窗下界对齐到完整父格。每次细步比较新旧索引中各轴值为 2 的位，任意一轴翻转就产生一个父面事件。即使三轴同时跨父面也只结算一次。父层保留自己的进入时间和下一面时间，用完整父格弦长判断有效性。细窗退出时继续使用该游标，处理因两层浮点舍入差异尚未结算的末段。
4. 每条轨迹保存窗口相对坐标。每轴 10 位能覆盖配置上限 63 × 16 = 1008 格，另用 1 位检查上下界。内部坐标使用 64 位，只有有效事件写入 32 位暂存字，利用空余位保存弦长是否合格。窗口和块对齐，取各轴高位可判断换块，低 4 位合成块内地址。
5. `stageTrace` 只在每条射线首次进入块或更换块时解析块指针。在同一个块中直接更新 `VoteTile`。跨块不会重启 DDA。块级优化减少的是块寻址次数，块内每个实际穿越格仍然保留。

### 并行写冲突与观测

若多路同时读取同一个计数字、各自加一再直接写回，多个 miss 可能只保留一票。本实现将 SIMD 分散写限定在各通道互不重叠的临时数组里。即使 8 条射线经过完全相同的格子，写入目的地址仍各不相同。每批结束后按输入顺序逐条合并到共享地图块。

- 每路先登记本路真实端点，再提交正长度穿越。各层排除各自的端点格。按原序保留首个亚体素端点和先前 log-odds，延迟遮挡查询仍使用同一条实测回波。
- 格内每次 miss 保留独立计数。每条射线自己的弦长先与本层阈值比较，再对有效标记求 OR。多次短擦边不会凭总长度产生清除票。
- 当某格既被穿越又命中时，`hit`、`crossed` 和 `qualified` 可同时成立，`clearVote()` 为假，概率只融合真实命中。饱和自由格也会先提交观测再略过无效概率更新。
- 每条射线各轴单调，某层最多经过 `1+(nx−1)+(ny−1)+(nz−1)` 个格。每路分配 `nx+ny+nz` 个事件位置，整帧复用同一批缓冲。当前两层的事件空间合计 `8 × 4 × (80+80+48+48+48+48) = 11,264` 字节。加上批输入状态，本次实测额外暂存约 12.75 KiB，与每帧输入点总数无关。

## 2. 正确性检查

- [几何对照](src/boundary_mapping/tests/hierarchical_check.cpp) 新增 3,492 组对照，覆盖轴向、棱角、端点前后一个浮点步长、正负方向、两种分辨率、三档盲区、多条重合射线、混合长度和 1–32 点批次。保留原来的 33,557 组分层几何测试。
- [多帧对照](src/boundary_mapping/tests/ray_updates_check.cpp) 新增 33 对 SIMD 与 block 的扫描，含 65,540 条重复射线、饱和后短转长再命中、窗口往返、随机重排、观测关闭和长度比例 0 / 1。逐格比较浮点 log-odds，并比较直接观测、代表端点、遮挡见证和帧间投票。
- [森林审计](src/boundary_mapping/tests/forest_audit.hpp) 每帧用格面交点排序独立核验粗层 307,200 格和细层 110,592 格的概率、直接观测与先验。四轮测试中两条路径的射线访问、命中、概率计数、状态变化、滑动和前沿计数一致，最终历史块与切片匹配归档。
- 宿主 Release、Noetic 容器 Release、ASan/UBSan 以及强制关闭 SIMD 的构建均通过 5 项 CTest。ROS 回放开启 `simd`，61 帧完成，44 个历史块与 MID-360 基准相同。最后一帧处理 7,003 条射线，日志记录 876 个批次。

## 3. 效率实测

Ryzen 7 9700X，Noetic 容器，Release，SQLite 临时内存盘。使用相同两组 MARSIM 森林录包，各 61 帧，两种模式各 4 轮，合计 976 帧。两种模式互换运行顺序。盲区 0.2 m，量程 12 m，观测深度 4，弦长比例 0.5。下表每行 244 帧，单位为 ms。

| 雷达 | 模式 | 射线 P50 | 射线 P95 | 局部建图 P50 | integrate P50 | integrate P95 |
|---|---|---:|---:|---:|---:|---:|
| MID-360 | block | 2.712 | 2.951 | 2.964 | 3.853 | 4.397 |
| MID-360 | simd | 1.563 | 1.745 | 1.809 | 2.688 | 3.198 |
| GENERAL_360 | block | 22.495 | 23.962 | 22.942 | 24.793 | 26.122 |
| GENERAL_360 | simd | 13.030 | 13.884 | 13.472 | 15.267 | 16.097 |

| 每个录包一轮，两层合计 | MID-360 | GENERAL_360 |
|---|---:|---:|
| SIMD 批次数 | 56,591 | 579,043 |
| 活跃通道占比 | 73.17% | 90.75% |
| 正长度穿越次数 | 23,597,874 | 265,962,788 |
| 连续同块穿越段数 | 1,764,324 | 18,261,486 |
| 每段平均穿越格数 | 13.38 | 14.56 |
| 射线 P50 降幅 | 42.39% | 42.08% |
| integrate P50 降幅 | 30.24% | 38.42% |
| integrate P95 降幅 | 27.27% | 38.38% |

`ray_ms` 包含归一化、裁剪、分批、暂存分配、向量步进和串行块提交。局部建图包含两层滑窗与帧末融合。`integrate` 另含同步历史提交。读包、点云转换、审计、RViz 和按需计算遮挡不在计时内。两组观测缓存容量均与 block 相同。`scratch_bytes` 的增量为 13,056 字节，是主要缓冲区容量估算，未统计整个进程 RSS。

这是 SIMD 步进与同块指针复用合在一起的收益。未单独量化各项贡献。射线长度差异大、点数很少或处理器不支持向量内核时，无法假定同样的加速比。测试不包含实飞机载平台或传感器真值评测。

## 4. 容器复现

```bash
cd /root/ws/diff_core
source /opt/ros/noetic/setup.bash
catkin_make -j3 -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
(cd build && ctest --output-on-failure -R '^(mapper|history|observation|hierarchical|ray_updates)_check$')
python3 -B src/Mapping_ws/analysis/ray_updates_bench.py "$(mktemp -d)/bench" --simd --repeats 4
```

脚本会验证实际 SIMD 批次数及有效射线数，遇到回退时停止效率比较。可在单独的核心测试构建中传 `-DMAPPING_ROS=OFF -DMAPPING_DISABLE_SIMD=ON` 验证回退。

```bash
roslaunch boundary_mapping forest_live.launch fine_grid:=true hierarchical_raycast:=true ray_updates:=simd
# 结束后，用同样的设置切换基准
roslaunch boundary_mapping forest_live.launch fine_grid:=true hierarchical_raycast:=true ray_updates:=block
```

把 `forest_live.launch` 改成 `forest_demo.launch` 可用固定轨迹，追加 `lidar:=2` 选择 GENERAL_360。查看在线日志 `simd_packets` 和 `block_runs`，分别为本帧 SIMD 批次数及同块穿越段数。离线 `mapping_replay` 使用 `--hierarchical --ray-updates=simd`。
