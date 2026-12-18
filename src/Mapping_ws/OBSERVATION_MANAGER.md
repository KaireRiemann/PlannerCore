# 每帧观测与双分辨率局部地图

## 两个独立的问题

概率地图回答一个位置目前有多大把握被占据。观测缓存回答某帧的传感器从哪里看，哪些地方有端点、穿越或遮挡证据。细地图回答同一个父格内部的几何分布。三者使用同一个世界原点和扫描时间戳，生命周期各不相同。

- **保留直接观测**。单层与逐次路径在 DDA 中写位图。[分层批量更新](RAY_UPDATES.md)在 DDA 中保留穿越与有效穿越标志，按块提交位图后再融合概率。即使概率完全没变，仍能知道本帧穿过了哪些格。
- **按需判断遮挡**。只在查询时沿有效命中射线向后延长。没有射线支持的地方保持未观测，不生成自由证据。
- **两层同时看原始扫描**。粗层覆盖整个窗口并独占历史写入权。可选细层在近场截断，保留重叠区的后验，新进入区域从未知开始。通过父格查询合并两层风险，不交换概率。
- **当前范围**。位图、短时投票、遮挡查询、双层局部概率、RViz 和测试均已实现。长期动态跟踪、细线识别、历史准入策略与预测避障仍需独立验证。保持原来粗层的分类写入规则，移动目标的回波仍可能写入粗历史。

## 数据路径

```text
同步扫描与位姿
  ├─ 粗窗与可选细窗换入，粗窗按需从历史分类恢复弱先验
  │   └─ 冻结概率，开始当前观测帧
  │       └─ 按盲区 / 量程 / 窗口裁剪，近场细步同步投父格，远场粗步
  │           ├─ 逐次或按块写入本帧证据和更新前分类
  │           └─ 命中优先计数、限幅与分类
  └─ 仅粗层已确认变化 → SQLite 历史与 Frontier
读取方
  ├─ direct / forEachObserved / hits / votes
  ├─ visibility / forEachOccluded 按需构建影子位图
  └─ layers 按父格查询细格支持情况
```

对应实现为 [Mapper](src/boundary_mapping/mapping/map_manager/map_manager.cpp)、[射线裁剪](src/boundary_mapping/mapping/local_probability_map/raycast.cpp)、[格内线段遍历](src/boundary_mapping/mapping/local_probability_map/grid_walk.hpp)、[批次接入](src/boundary_mapping/mapping/local_probability_map/rolling_buffer.cpp)、[观测帧](src/boundary_mapping/mapping/observation_manager/observation_manager.hpp)和[细层](src/boundary_mapping/mapping/fine_obstacle_map/fine_map.cpp)。

## 1. 如何判读一帧

以同一格为单位，所有数值在本帧冻结概率的基础上判断。`L` 为 log-odds。局部滑入恢复发生在本帧开始前，历史先验不产生观测。每格保留以下五个位平面。

| 位平面 | 置位条件 |
|---|---|
| `hits` | 有真实有效端点落在当前量程和窗口内 |
| `passes` | 有射线在该格内穿过正长度线段，排除这条射线自己的命中格 |
| `long_passes` | 至少一条射线的格内有效长度达到 `min_chord_fraction × resolution` |
| `was_free`、`was_occupied` | 该格首次直接观测时的融合前分类。已观测且两位均为零表示原本不确定 |

有效长度为 `min(下一格边界距离, 截止距离) − 当前进入距离`。默认最短长度取格宽的一半，粗层 0.125 m，细层 0.0625 m。正好擦过棱角的零长度段不计入。短线段不能通过同帧叠加凑够门槛。

| `visibility(g)`，按优先级 | 判断 | 可作独立清除票 |
|---|---|---|
| Outside | 不在这一帧的窗口 | 否 |
| Hit | 至少有一次命中，穿越位仍然保留 | 否 |
| Traversed | 无命中且有足够长的穿越 | 是 |
| Grazed | 只有短穿越 | 否 |
| Occluded | 没有直接观测，有已测近端回波的延长线充分穿过该格 | 否 |
| Unobserved | 未找到上述证据，包括盲区、量程外、扫描空洞和缺失回波 | 否 |

`direct(g)` 只有直接证据，窗外与未见都返回空标志。需要区分窗外时使用 `visibility` 或检查该帧的 `window()`。同帧既命中又穿越属于几何混合，不投清除票。格内有一条合格穿越也不能证明格内每个点都自由。新门槛仅作用于观测接口，原概率更新仍使用原有正长度 miss 计数，以便逐格对照。

### 遮挡证据的边界

在一条射线上，3 m 处的命中能解释为什么后方 5 m 的格这次没看到。若没有任何回波，或 5 m 的格在另一方位，就没有这条证据。实现从每个命中格**第一个有效端点的真实坐标**向后延长到当前层的窗口或量程，排除一切有直接观测的格。结果只描述有遮挡见证的方向，无法证明整个体素不可见。

为限制内存，重复落在同格的其他端点不保留。因此不同点序可能改变遮挡候选，也会漏掉部分遮挡方向。没有见证时保守地返回未观测。传感器输入没有束 ID、发射表或多回波分组。这里假设有效返回能作为遮挡证据，若上游提供多回波，应先明确每束的遮挡规则。被遮挡区域不写 miss、不更改概率、不产生历史删除。

首次查询没有直接证据的格可能触发该帧整张影子位图构建。其代价与代表端点数及其剩余射线长度有关。后续查询直接读位。只查询 `direct`、`votes` 和 `hits` 时没有额外延长射线。

## 2. C++ 使用方式和内存

```cpp
mapping::Config cfg;
cfg.observation_frames = 4;
cfg.min_chord_fraction = 0.5;
cfg.fine_grid = true;
mapping::Mapper map(cfg, db_path, map_id);
map.integrate(origin_world, points_world, stamp_ns);
const auto& history = map.observations();
const auto g = map.grid(candidate_world);
if (const auto* frame = history.frame()) {
    auto direct = frame->direct(g);
    auto visibility = frame->visibility(g);
    auto recent = history.votes(g);
    for (const auto& s : frame->hits()) {
        // s.endpoint 为代表回波坐标，s.previous_log_odds 为冻结先验
    }
    frame->forEachObserved([](mapping::Index cell, mapping::Evidence e) {
        // e.hit、e.crossed、e.qualified、e.before、e.clearVote()
    });
}
if (map.contains(g)) {
    auto result = map.layers(g);
    auto conservative = result.strict();
}
if (const auto* fine = map.fineMap()) {
    auto child = fine->grid().grid(candidate_world);
    if (fine->grid().contains(child)) {
        auto state = fine->local(child);
        auto support = fine->grid().observations().votes(child);
    }
}
```

- `frame(0)` 为最新帧，`frame(1)` 为上一帧，未保留时返回空指针。每帧独立保存世界窗口、雷达原点、帧号和纳秒时间戳。查询历史帧必须传世界格坐标，不能传当前环槽编号。跨帧消费者在下一次 `integrate` 前完成读取或复制感兴趣的结果。当前接口按单写者、同线程使用，遮挡缓存也在查询时写入。
- `votes` 给出覆盖帧数、命中帧数、混合帧数、有效清除帧数、仅擦过帧数和最近命中、清除时间。`mixed` 是 `hits` 的子集。`covered` 表示在窗口内，包含遮挡和未观测。它不代表有效视线数。票数按帧计算，概率增量仍按射线计算。历史长度按帧限制，掉帧后需用 `stampNs()` 再筛选时间跨度。旧调用若省略时间戳则为 0，在线与录包已传入消息时间。
- 每个触达块分配 5×512 B 位图，按槽高水位复用。重用一帧时只清其原活动块。4 帧、75 块的五个位平面最多约 750 KiB，另有代表回波数组、索引等。需要遮挡时再分配每帧每槽 512 B。`payloadBytes` 统计容量和已分配位图，排除分配器、概率数组、计数器、ROS 及数据库。代表回波数组随每帧不同命中格数量增长，缓存总量受帧数和窗口格数限制。
- DDA 遍历仍按格执行。环形缓冲区在窗口移动时重建相对块到物理槽的短表，内层按相对索引读表，避免逐格进行三轴有符号取模。记录步骤不向 SQLite 发起查询，不复制整帧点云。

## 3. 细地图如何进入、离开粗地图

**粗层始终覆盖内区和外区，不在中间挖洞。** 粗格的每帧概率只由本帧射线在父格上的命中和穿越更新。细层查询有独立依据，两层使用同一扫描，证据相关，不能把细格 log-odds 再累加回粗格。

| | 粗层 | 细层 |
|---|---|---|
| 默认格宽 | 0.25 m | 粗层的一半，即 0.125 m |
| 每轴块数 | 5 × 5 × 3 | 3 × 3 × 3 |
| 窗口范围 | 20 × 20 × 12 m | 6 × 6 × 6 m |
| 每次跨块移动 | 4 m | 2 m |
| 单轴移动一块时换入 | 15 块 | 9 块 |
| 历史写入 | 提交已确认分类变化 | 无 |

选择整数 2 倍细分的原因是每个粗格正好对应 2³ 个子格。世界格索引 `g` 对应 `2g + {0,1}³`。负坐标也适用。细层边界总在完整父格边界上，避免跨层部分子格需要插值。粗窗每轴至少 3 块才能开启细层。当前不支持任意非整数细分。

| 发生的变化 | 具体处理 |
|---|---|
| 细层进入已有粗地图的区域 | 只清空新换入的细块，从未知开始。当前及未来扫描按真实端点和路径更新。粗层确认占据仍可提供风险约束 |
| 细层重叠区 | 世界格对应同一物理槽，完整概率保留。未动的块不复制，不重放前几帧 |
| 细层退出，但粗层仍覆盖 | 回收细格。粗层一直在独立融合，无需降采样、重算或写入第二份历史 |
| 粗层也退出 | 已经提交的分类由历史层负责，返回时只恢复粗层弱先验 |
| 目标端点在细窗外 | 细层仍接收细窗内真实穿越，边界处不制造命中。粗层可正常接收真实命中 |
| 再次进入原细区 | 不使用陈旧细节。重新观测之前为未知，近期观测缓存可供候选复核，但不自动重放到后验 |

粗格的已知状态不能唯一确定 8 个子格。例如两个回波各落在一个不同子格时，父格有 2 次命中，可以确认占据；两个子格各只有 1 次命中，均未确认。反之，细杆占据一个子格时，其余子格的背景射线可能把父格清为空闲。`layers(g)` 同时返回粗状态、是否有细覆盖、细占据数和细空闲数，避免调用方丢失这类冲突。

`strict()` 只用于保守的栅格查询。细窗内任一子格占据或粗格占据都返回占据。只有粗格空闲且 8 个子格全空闲才返回空闲，其余返回未知。细窗外回到粗层结果。该规则可能留下大量未知，不能直接当成完整规划器。**当只有细层看见的障碍移出细窗时，它的细节与否决权会丢失。** 若要长期保留，建议单独增加按世界父格索引的稀疏风险摘要，携带观测时间、几何支持和失效规则，避免用旧细格后验覆盖整个粗格。

### 计算成本与后续扩展

滑动不回放历史扫描。双层默认采用[分层射线遍历](HIERARCHICAL_RAYCAST.md)，近场细步同时更新粗格，离开细窗后只走粗步。设置 `hierarchical_raycast:=false` 时，保留原来的独立双层 DDA。细窗调小会减少部分路径长度，但原点附近射线很密，不能按体积比估算算力。当前细层是固定容量稠密环形缓冲，概率数组 432 KiB，27 个块的计数池全部分配时另需约 446 KiB。本文实测的观测缓存不包含这两项。

如果需要进一步降低成本，可先用粗层的当前命中、已知细目标和冲突格选出小部分需要细化的父块。必须同时保留可见穿越和旧目标的清除机会。只对端点位于细窗内的射线做细化会漏掉背景穿越。另一项候选是将内区一次细 DDA 的相邻子段按父格合并，每条射线在父格只计一次，父格端点优先。需要重新证明负坐标、边界裁剪与窄段的一致性后再替换当前双遍历基线。

## 4. 面向后续障碍物的接口

- **细小物体**。遍历 `hits()` 获取亚体素坐标，关联细格和邻域的跨帧命中。可对照 3 帧中 2 帧有几何支持的候选。`mixed` 频繁出现时保留原始几何证据，不把擦过当作清除。需要验证一条射线是否穿过具体细杆时，应在原始扫描仍可用时另算点到射线的距离。单格穿越位不包含每条射线的方向。
- **动态物体**。优先筛选 `e.hit && e.before == State::Free`，再结合此前多个独立清除帧、真实位移和位姿误差。历史恢复的弱自由先验也会满足此条件，必须要求真实观测支持。`Occluded` 与 `Unobserved` 都不能作为离开证据。动态目标超时也不应直接写成空闲。
- **避免误用**。静态 MID-360 森林的 61 帧中就有 16,661 格次在旧空闲格上命中。混合证据也有 88,964 格次。单个冲突条件不足以判断运动。若今后要拦截写盘，应在 `buffer.flush` 和 `History::commit` 之间增加准入策略，明确处理拒绝后再确认的重试，不能只靠分类跳变。

## 5. 编译、显示与复测

在 Noetic 容器里从 diff_core 根目录执行。当前已编译。

```bash
cd /root/ws/diff_core
source /opt/ros/noetic/setup.bash
catkin_make -j3 -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11473
roslaunch boundary_mapping forest_live.launch fine_grid:=true
```

`mapping.launch`、`forest_live.launch`、`forest_demo.launch` 都支持 `observation_frames:=4`、`min_chord_fraction:=0.5`、`fine_grid:=false`、`hierarchical_raycast:=true` 和 `ray_updates:=block`。帧数可设 0–8，0 关闭观测留存，细层仍可独立运行。长度比例范围 0–1，0 接受任意正长度段。实时与回放 RViz 均增加 Observations 组，子项默认关闭。可先关闭 Local map 和 History 的占据显示，避免粗格遮住细格。紫色大框是粗窗，青色小框是细窗。

| 图层 | 话题后缀，前缀为 `/boundary_mapping/` | 内容 |
|---|---|---|
| Frame hits | `observed_hit` | 本帧真实命中格心，含混合格 |
| Clear votes | `observed_clear` | 有效穿越且没有同帧命中 |
| Behind returns | `observed_shadow` | 有回波遮挡见证且没有直接观测。开启时产生额外计算 |
| Fine occupied | `fine_occupied` | 细窗内已确认占据，需开启 fine_grid |

![实时仿真中粗层命中与细层占据](results/observation/rviz.png)

![实时仿真中命中、有效穿越与遮挡见证](results/observation/visibility.png)

### 验证与性能

```bash
(cd build && ctest --output-on-failure -R '^(observation|mapper|history)_check$')
python3 src/Mapping_ws/analysis/observation_bench.py "$(mktemp -d)/report"
```

复测脚本读取本机 `runs/forest/lidar{2,3}/forest.bag`，也可用 `--bags` 指定 [MARSIM 生成目录](FOREST_MAPPING.md)。默认每模式三轮，轮换执行顺序，临时库放在 `/dev/shm`，减少同步存储设备抖动。使用 `--tmp /tmp` 等路径可另测指定文件系统。该脚本会对照既有森林基准，场景或扫描配置变更后要单独建立新基准。

- [单元测试](src/boundary_mapping/tests/observation_check.cpp) 覆盖同帧证据冲突、短段、饱和跳过、遮挡、盲区、量程、负坐标、缓存淘汰、跨层冲突和随机移动。宿主 Release、ASan/UBSan 和 Noetic 容器内 3 项核心测试均通过。
- [独立对照](src/boundary_mapping/tests/forest_audit.hpp) 通过排序线段与格平面的交点计算穿越格和格内长度。粗层每帧核对 307,200 格，启用细层时额外核对 110,592 格。两种雷达各 61 帧，3 种模式各 3 轮共 1,098 帧。观测开启时核对直接证据与先验，逐格概率、历史分类和六向前沿均通过。最终历史块与切片也和旧版归档一致。遮挡由合成射线测试覆盖，森林没有逐格遮挡真值。
- 固定路线中细窗在第 18、27、42、51 帧移动，粗窗只在第 27、42 帧移动。实时 MARSIM 验证另取得 65 组同时间戳的四路调试消息，抽查命中、有效穿越与遮挡三者互斥，且细占据非空。

以下是原独立双层基线。分层模式的计时与同机双层复测见[分层对照](HIERARCHICAL_RAYCAST.md)。

| 三轮统计，各 183 帧 | MID-360 | 通用 360° |
|---|---:|---:|
| 关闭观测，粗层局部 P50 | 2.20 ms | 20.76 ms |
| 开启四帧观测，粗层局部 P50 | 2.58 ms | 23.29 ms |
| 四帧观测缓存峰值，粗层 | 0.88 MiB | 1.57 MiB |
| 额外开启细层，细层单独 P50 | 3.18 ms | 28.75 ms |
| 细层四帧观测缓存峰值 | 0.52 MiB | 0.77 MiB |
| 双层 integrate P50 / P95，临时内存盘 | 6.76 / 7.48 ms | 54.13 / 57.09 ms |

[原始数据](results/observation/frames.csv)和[汇总](results/observation/summary.json)。粗层局部耗时包含滑窗、射线和融合。双层 integrate 另含细层、SQLite 提交。计时不含审计、图层发布、遮挡懒计算、渲染与消息转换，不能代替实际磁盘及机载全链路测试。
