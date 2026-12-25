# 森林回放中的探索起点与历史连通性

**先检查无人机能否从当前位置规划出第一段。** 四组回放的前 10 帧都处于静止状态，没有一帧满足现有直线预览的起点余量要求。即使选到了完美视点，沿用该走廊构造也无法从这些帧启动。后续位移由录包预先给定，移动后通过检查的帧不能用于证明自主启动成功。

## 采样条件

基于 diff_core `2628d92` 的 [mapping_replay](../../src/boundary_mapping/mapping_replay.cpp) 做临时离线插桩，未改动运行节点。按[森林实验](../../FOREST_MAPPING.md)使用 `runs/forest/lidar{2,3}/forest.bag`，每包各回放两遍，每遍从空库开始。各有 61 对同戳的 `/cloud_registered` 和 `/Odometry`，无失配，10 Hz，世界系机体与雷达原点重合，z 恒为 2 m。两包是同一路线的不同传感器模拟，四组数据不构成四次独立飞行。

| CSV 标识 | 建图盲区 / 量程 | 来源 |
|---|---|---|
| default | 0.5 / 8 m | 回放不带场景开关，使用 [Config](../../src/boundary_mapping/mapping/local_probability_map/rolling_buffer.hpp) 默认几何参数。保留录包的零外参 |
| forest | 0.2 / 12 m | 回放带 `--forest`，对应[仿真传感器配置](../../src/boundary_mapping/simulation/forest_3.yaml) |

两组都用 0.25 m 粗格、4 帧观测环，关闭细层，不使用 BeamFrame。改变的是同一份点云的建图截断参数，两个参数一起改变，不能分离各自的因果贡献。仿真数值不适用于推定实机盲区。

## 1. 起点检查

[逐帧记录](start.csv)保留采样时间、机体位置、两次判定及各类缺证格数。使用 [preview.yaml](../../src/motion_planner/config/preview.yaml) 和 [checkPreview](../../src/motion_planner/src/frontend/preview.cpp) 的时效及空间参数。每次 `Mapper::integrate` 后冻结 `MapView`，按下列步骤复算。

1. 令 p 为机体位置，查询最晚使用时刻为扫描时间加 500 ms，证据寿命 1000 ms，机体半边长 0.20 m。记录 `checkSegment(p, p, query)`。
2. 令 m 为三轴均为 0.05 m 的余量向量，记录 `checkRegion({p - m, p + m}, query)`。[走廊](../../src/boundary_mapping/mapping/corridor/box_corridor.cpp)的第一只盒必然包含该闭盒。检查已计入机体，无需重复膨胀。通过仅说明具备必要条件。
3. 按 [MapView::scan](../../src/boundary_mapping/mapping/geometry/collision.cpp) 相同的向外舍入和接触规则，用 `inspect` 枚举第二次检查涉及的体素。下层指格号相对 `locate(p)` 的 z 偏移为 −2。逐帧汇总，重复出现的格重复计数。

| 配置 | 雷达 | 机体起点 Clear / 61 | 带余量 Clear / 61 | 前 10 帧带余量 Clear | 带余量 Unknown / Unverified 格次 |
|---|---|---:|---:|---:|---:|
| default | GENERAL_360 | 35 | 26 | 0 | 146 / 318 |
| default | MID-360 | 29 | 0 | 0 | 439 / 812 |
| forest | GENERAL_360 | 61 | 50 | 0 | 0 / 22 |
| forest | MID-360 | 61 | 0 | 0 | 333 / 489 |

所有未通过的判定均为 `Indeterminate`。两组 MID-360 中，机体半边长加余量恰好等于一个格宽。闭盒下界 z = 1.75 m 与下方 [1.50, 1.75] m 体素接触，按现有规则该层也要验证。每组该层累计 800 格次，333 次 Unknown，467 次 Unverified，无一次 Free。只检查机体时下界为 1.80 m，避开了这层。该差异能解释 forest 组为何起点全部通过、起点余量盒全部未证实。未证实不能推出实际存在障碍。

**下一轮实验**应分开记录机体、走廊余量、首段扫掠及停车段的通过率。对机体本身缺证的情况，先检查外参、有效视场、近场观测源和初始化条件。对仅额外余量缺证的情况，可试验在已验证的空间内构造非对称走廊，保留真实机体与误差包络，并单独验证最终连续曲线。不能把不可观测体素直接置空，也不能从这组录包得出修改实机几何限值的结论。

## 2. 一个存储块内有多少条不同的探索分支

[逐块记录](components.csv)按最后一帧的世界块号排列。用 [History](../../src/boundary_mapping/mapping/global_history_map/history_storage.hpp) 在回放库副本中分页遍历 `pending`，每块读取 `candidates`。从每个尚未访问的面所属自由格开始，在本块所有历史 Free 格上按六邻接洪泛，允许穿过没有前沿的自由格。按分量统计它承载的有向面数。最大分量按面数选取。每组的块数和面数均与本次回放最后一行一致，forest 两组也与已存的 [lidar2](../forest/lidar2/frames.csv) 和 [lidar3](../forest/lidar3/frames.csv) 一致。

| 配置 | 雷达 | 有前沿块 | 多分量块 | 带前沿分量总数 | 单块最多分量 | 有向面数 | 每块仅保留最大分量会遗漏的面 |
|---|---|---:|---:|---:|---:|---:|---:|
| default | GENERAL_360 | 61 | 55 | 309 | 16 | 27,955 | 2,968 |
| default | MID-360 | 42 | 34 | 208 | 12 | 28,434 | 2,532 |
| forest | GENERAL_360 | 66 | 58 | 406 | 28 | 35,479 | 4,635 |
| forest | MID-360 | 44 | 37 | 271 | 15 | 35,326 | 3,810 |

这里没有跨块合并、机体膨胀、任务域或视点筛选。分量可能在相邻块重新连通，也可能很小，无法容纳机体。表中数量衡量的是存储分块对连通性的表达能力，不能当作可到达任务数。实际建图应允许一个块有多个入口、多个分量，并保留没有前沿但可供通行的中间块。
