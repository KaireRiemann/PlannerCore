# 分层射线遍历与独立双层对照

开启 `fine_grid:=true` 时默认使用分层路径。`hierarchical_raycast:=false` 可切回独立双层。不开细窗时保持单层。实现入口为 [Mapper::integrate](src/boundary_mapping/mapping/map_manager/map_manager.cpp)，核心为 [raycastHierarchical](src/boundary_mapping/mapping/local_probability_map/hierarchical_raycast.cpp)。

本文性能表保留原分层逐次写入基准（`ray_updates:=direct`）。当前 ROS 双层默认按块合并观测（`ray_updates:=block`），详见[自由格更新的四模式对比](RAY_UPDATES.md)。

## 1. 一次近场遍历如何更新两个分辨率

两层共用世界原点，格宽分别为 `r` 和 `h=r/2`。格索引取 floor，块宽 16 格。细窗每次移动 16 个子格即 8 个完整父格，六个窗面都在父格面上。粗窗每轴至少 3 个块。传感器位于两窗内，沿射线离开凸的细窗后不会再进入。不能直接把这个实现套到旋转窗口、偏移原点、非整数分辨率比或传感器在窗外的情况。

```text
传感器     盲区末端            细窗出口                   回波
  o ─────────┆──┬──┬──┬──┬──┬──┆─────┬─────┬─────┬─────●
    细格     │ 0│ 1│ 2│ 3│ 4│ 5│
    父格     │  A  │  B  │  C  │  D  │  E  │  F  │  G
    事件       miss  miss  miss   miss  miss  miss   hit
    驱动      └── 细格跨面事件 ──┘└─── 继续粗格步进 ─────┘
```

示意图沿轴，斜射线在同一父格里穿过的子格数可变。对同一条射线，一个凸父格和射线的交集只有一个连续区间。因此当前父格坐标与进入距离足以去重，无需逐射线哈希表、全图时间戳或保存子段列表。

1. 每帧先完成两个环形窗口的滑动和观测帧初始化。每条射线只归一化一次，按量程、盲区和两层窗口分别计算有效区间和真实命中。盲区覆盖整个近场时直接走粗层。
2. 近场由细格 DDA 驱动。父索引为 `floor(child/2)`，例如 −1 和 −2 都对应 −1。按轴记录三位掩码，正向离开奇数子格、负向离开偶数子格会跨父面。一次细步的跨轴集合为 `axes`。`axes & mask` 非零时只结算一个父格，之后 `mask ^= axes`。穿过棱、角时同时切换对应轴。
3. 用米为单位的射线参数保存父格进入距离和下一组父面距离。父层穿越长度由 `min(t_exit,t_end) - t_enter` 计算。仅提交正长度段。沿用粗层自身的面时间递推和并轴容差，避免把细层舍入误差带到粗层。这里仍需维护父格坐标、面时间和概率写入，只省掉近区独立的粗射线扫描。
4. 出细窗时先处理仍未结算的父格，通常只有末格。随后沿用粗层整数坐标、进入距离和下一面时间。没有在窗面交点重新取整，也没有给交点添加固定偏移。粗层一直走到真实目标、量程或粗窗边界。
5. 两层各自写入 [观测证据](OBSERVATION_MANAGER.md) 并按原有命中优先规则批量融合。只有粗层提交历史分类和前沿更新。滑动时无需把子格后验再加回父格，也不需要重放旧扫描。

## 2. 边界约定与计票

| 情形 | 规则 |
|---|---|
| 同一射线在父格内跨多个子格 | 一次父穿越。按父格总弦长判断是否合格，不能对子格布尔值做 OR |
| 该射线命中父格中的最后一个子格 | 父格只收 hit。之前经过的其他子格仍可收细层 miss |
| 不同射线重复经过同一个父格 | 每条射线各有一票。帧内命中优先，观测位图仍保留命中与穿越并存 |
| 量程截断、窗面截断 | 裁剪不生成命中。若实际回波恰在细窗上界，仅粗层可命中。下界属于细窗 |
| 沿负方向从格面开始 | 穿越从行进侧的格起步。真实端点始终按半开区间归属，方向不改变端点归属 |
| 同时跨两轴或三轴 | 每层独立按各自面时间的 16 倍机器精度相对容差并轴，零长度段不计票 |

例如 `r=0.25 m`，长度比例为 0.5。从 (0.05, 0.15, 0) 指向 (0.24, 0.34, 0)，在第一个父格内的两段约为 0.106 m 和 0.035 m。分别与父阈值 0.125 m 比较都会漏判，完整父段 0.141 m 达标。若该父格本身含真实回波，则即使弦长达标也不能发出同射线的清除票。

`min_chord_fraction` 只影响观测证据的 `qualified`，没有变更旧概率模型对短穿越的计数方式。每条射线新增临时空间为 O(1)，双层概率数组、观测环、历史存储结构保持不变。

## 3. 正确性与性能实测

[合成差分测试](src/boundary_mapping/tests/hierarchical_check.cpp) 在 0.25 m 和 0.2 m 格宽、三档盲区下，对照独立双层。共 33,557 组，覆盖轴向、反向、对角、窗面前后一个浮点步长、量程裁剪、盲区越窗、重复射线、无效输入及固定种子随机射线。单射线要求每层访问数等于该层当前帧观测格数，防止同格重复计票被饱和概率掩盖。同时核对命中样本、穿越、有效长度标记、先前分类、log-odds、计数和融合结果。

森林测试使用两组 MARSIM 录包，每组 61 帧、每种模式 3 轮，逐轮交换先后顺序，共 732 帧。盲区 0.2 m，量程 12 m，保留 4 帧观测，粗窗 20 × 20 × 12 m，细窗 6 × 6 × 6 m。每条轨迹细窗滑动 4 次，粗窗滑动 2 次。

- [参考实现](src/boundary_mapping/tests/forest_audit.hpp) 对格平面交点排序，逐帧核验粗层 307,200 格和细层 110,592 格的概率及直接观测证据，同时检查历史与六向前沿。全部通过。
- 两种路径逐帧的射线数、命中、访问、实际计数、融合数、滑窗与历史变化一致。两组数据的历史变化累计数分别为 61,142 和 117,813。最终 SQLite 块记录与切片均匹配原有归档。
- 两种模式的观测缓存峰值相同。MID-360 粗 / 细分别为 919,808 / 541,952 字节，GENERAL_360 为 1,648,896 / 804,096 字节。这是观测数据量，不包含进程其余内存。

| 每帧毫秒，独立双层 → 分层 | MID-360 | GENERAL_360 |
|---|---:|---:|
| 双层射线 P50 | 5.588 → 5.018（−10.19%） | 51.519 → 44.580（−13.47%） |
| 双层射线 P95 | 6.205 → 5.500 | 54.114 → 47.223 |
| 双层局部建图 P50 | 5.724 → 5.168 | 51.700 → 44.740 |
| integrate P50 | 6.664 → 6.076（−8.83%） | 53.532 → 46.720（−12.72%） |
| integrate P95 | 7.551 → 6.878 | 56.162 → 49.410 |

一次回放中，MID-360 有 6,843,456 / 9,888,100 次粗格穿越位于近场，交接 215,023 次。GENERAL_360 有 77,462,929 / 110,829,438 次粗格穿越位于近场，交接 2,924,251 次。这约 69%–70% 的粗格穿越由细步事件驱动，仍要逐格写证据、进行概率计数，不能把这个占比当作整体加速率。

[逐帧 CSV](results/hierarchical/frames.csv) · [汇总 JSON](results/hierarchical/summary.json) · [复现实验](analysis/hierarchical_bench.py)

- `both_rays_ms = ray_ms + fine_ray_ms`。独立模式分别测两遍，分层模式的联合遍历记入 `ray_ms`，`fine_ray_ms` 为 0。
- `both_local_ms = slide_ms + ray_ms + fusion_ms + fine_ms`。`slide_ms` 包含两窗准备，`fine_ms` 含细层融合与独立模式的第二遍射线，不再额外累加 `fine_ray_ms`。
- `ms` 为完整 `Mapper::integrate`，含同步历史提交。测试环境为 Ryzen 7 9700X、Noetic 容器、Release、SQLite 临时内存盘。读包、消息解码、参考审计、RViz、延迟遮挡查询均在计时外。测试验证两条实现的一致性，未评估真实传感器误差或机载实时性。

## 4. 容器内复现

```bash
cd /root/ws/diff_core
source /opt/ros/noetic/setup.bash
catkin_make -j3 -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
(cd build && ctest --output-on-failure -R '^(mapper|history|observation|hierarchical)_check$')
python3 -B src/Mapping_ws/analysis/hierarchical_bench.py "$(mktemp -d)/bench"
```

实时手动飞行可用下列命令，每次运行一种模式。也可将 `forest_live.launch` 换成 `forest_demo.launch` 固定轨迹，追加 `lidar:=2` 切到 GENERAL_360。节点日志 `near_passes` 和 `handoffs` 在分层模式下统计近场父穿越与离开细窗后仍有有效射程的射线数量，独立模式下这两个分层专用计数为 0。`rays_ms` 为两层总射线时间。

```bash
roslaunch boundary_mapping forest_live.launch fine_grid:=true hierarchical_raycast:=true ray_updates:=direct
# 结束上一场仿真后切换到独立双层
roslaunch boundary_mapping forest_live.launch fine_grid:=true hierarchical_raycast:=false
```

直接运行 `mapping_replay` 时，旧参数 `--fine` 继续表示独立双层，新增 `--hierarchical` 表示分层双层，均可搭配 `--forest` 使用。
