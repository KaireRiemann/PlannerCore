# 滑窗之外，怎样记住还没探索完的区域

后续的 [边界编码与底层接口](BOUNDARY_HISTORY_DESIGN.md) 给出了可运行的 C++17 原型。本文的逐格位图作为对照基线，新原型在磁盘上保存分类跳变和块级面数，按需恢复具体前沿。

本文给出 `diff_core` 的设计建议。配套的 [离线检查](analysis/frontier_memory_check.py) 只验证离散栅格与前沿索引，ROS 节点仍保持[现有行为](INCREMENTAL_MAP_ANALYSIS.md)。

**建议保留三种不同寿命的数据。** 局部窗口保存实时概率和避障所需的细节。全局按需保存已观测空间的压缩分类。探索器只为有剩余任务的区域保留可查询的记录。即使局部窗口已经滚走、上一次任务已经结束，也能从全局分类重新判断哪些地方还有未知空间。

## 1. 先看一个岔路口

无人机从走廊经过 A、B 两个门口，只进入了 A。返回时，A 的门口、房内和 B 的门口都已滑出局部窗口。

| 实际发生的事件 | 需要留下的证据 | 再次规划时的结果 |
|---|---|---|
| 第一次看到门口 | 两个门口的空闲格各有面邻接未知格 | A、B 都有待探索边界 |
| 飞到 A，但被遮挡，门内仍未知 | 保存尝试次数、遮挡原因和重试条件 | A 暂缓或换视点，B 仍候选 |
| 看清 A 入口，里面还有走廊 | 原未知格变空闲，深处有新的空闲与未知交界 | A 的边界向内移动，任务可以延续 |
| 看清 A 尽头的墙 | 原来指向未知区的面已得到观测，墙后没有直接可见的通道 | 关闭这条边界，不能据此声称墙后全部探索完 |
| 远离，退出进程，再次载入 | A 的已知空间留在磁盘，B 的边界仍在索引中 | 可直接查询 B，A 门口不会凭空再生 |
| 后续证据表明 A 的门已打开 | 更新静态分类，重新检查相邻面 | 如有通向未知区的新边界，允许重新立项 |

**判断的最小单位是从一个空闲格朝某个方向看过去的面。** 一个格子可能同时朝向两条未知通道，只探索了东边，北边仍然有效。只存质心、到访坐标、一个块的 `explored=true` 或未知格总数都无法区分这两条通道。离开窗口只改变数据驻留位置，不能触发“已探索”。

## 2. 三份代码分别能提供什么

| 来源 | 可复用机制 | 接到这里需要补的部分 |
|---|---|---|
| [ROG-Map](https://arxiv.org/abs/2302.14819) 的本机 [SlidingMap](/home/diffbot/ros1_ws/splineSuper/src/SUPER/rog_map/src/rog_map/sliding_map.cpp#L115) 和 [ProbMap](/home/diffbot/ros1_ws/splineSuper/src/SUPER/rog_map/src/rog_map/prob_map.cpp#L517) | 固定大小环形数组，保留交集，清理离开窗口的条带。大跳变可重置窗口 | `resetCell` 会清零概率并撤销相关计数。必须区分滑窗清理和真实的观测变化，禁止把清理同步到历史 |
| FUEL 的 [FrontierFinder](https://github.com/HKUST-Aerial-Robotics/FUEL/blob/main/fuel_planner/active_perception/src/frontier_finder.cpp#L49-L150) | 根据地图变化范围检查活动簇和休眠簇，撤销失效簇，再扩展、聚类、筛选 | [frontier_flag_](https://github.com/HKUST-Aerial-Robotics/FUEL/blob/main/fuel_planner/active_perception/include/active_perception/frontier_finder.h#L102) 参与聚类去重，簇失效时会清除。[簇编号](https://github.com/HKUST-Aerial-Robotics/FUEL/blob/main/fuel_planner/active_perception/src/frontier_finder.cpp#L360-L390) 会重排，两者都不能充当跨任务记忆 |
| 本项目 [shiftMaps](../Localization_ws/src/incremental_map_publisher/include/rolling_map/rolling_grid_map_manager.hpp#L172) | 27 块活动窗口，移动重叠块的所有权，换出旧块、按需加载 | [GridMap](../Localization_ws/src/incremental_map_publisher/include/rolling_map/grid_map.hpp#L19) 只登记命中格，[文件](../Localization_ws/src/incremental_map_publisher/include/rolling_map/file_utils.hpp#L174) 只有计数和键。未命中可能是自由，也可能从未观测。[节点启动](../Localization_ws/src/incremental_map_publisher/include/rolling_map/rolling_map_node.hpp#L65) 还会清理旧文件，历史库需要独立目录和可恢复索引 |

本机相邻工程 `Exploration` 有一个更直接的参考。[CoarseFrontier](/home/diffbot/ros1_ws/Exploration/src/Diff_Exploration/mapping/frontier_grid/include/frontier_grid/frontier_struct.h#L21) 记录粗区域状态和未知数，[UpdateFrontier](/home/diffbot/ros1_ws/Exploration/src/Diff_Exploration/mapping/frontier_grid/src/frontier_grid.cpp#L274) 按新增观测扣减未知数并触发状态迁移。可借用这种区域摘要，但其[初始化](/home/diffbot/ros1_ws/Exploration/src/Diff_Exploration/mapping/frontier_grid/src/frontier_grid.cpp#L93) 遍历整个边界并为每个区域分配视点数组。大范围场景建议只在已触及的区域建记录，视点按需采样。覆盖率用于排序，防止一个很小的门洞被高覆盖率直接过滤。

### 两种 Frontier 定义需要统一

- 本机 ROG-Map 的 [isFrontier](/home/diffbot/ros1_ws/splineSuper/src/SUPER/rog_map/src/rog_map/prob_map.cpp#L136) 在未知一侧判断，要求附近存在已知空闲格。[FreeCntMap](/home/diffbot/ros1_ws/splineSuper/src/SUPER/rog_map/include/rog_map/free_cnt_map.h#L69) 更新 3×3×3 邻域，角接触也可产生候选。
- FUEL 在[空闲一侧搜索](https://github.com/HKUST-Aerial-Robotics/FUEL/blob/main/fuel_planner/active_perception/src/frontier_finder.cpp#L99-L144)，用[六面邻居](https://github.com/HKUST-Aerial-Robotics/FUEL/blob/main/fuel_planner/active_perception/src/frontier_finder.cpp#L796-L810)判断是否接触未知。聚类扩展可检查 26 邻域。

建议全局统一采用后一种规则，方便将边界归属到已分配的空闲块。局部可以保留 ROG 计数加速，但历史层根据统一的占据分类重算，避免两侧重复、对角连接和滑窗外沿产生假候选。任务范围外、虚拟地面和天花板外不作为待探索未知区。

## 3. 内存应该花在哪里

FUEL 的 [SDFMap 初始化](https://github.com/HKUST-Aerial-Robotics/FUEL/blob/main/fuel_planner/plan_env/src/sdf_map.cpp#L55-L67) 按整个配置包围盒分配数组。按常见平台计，5 个 double、3 个 short、3 个 char 合计 49 B/格，另加 [FrontierFinder 的标记](https://github.com/HKUST-Aerial-Robotics/FUEL/blob/main/fuel_planner/active_perception/src/frontier_finder.cpp#L22-L24) 约 50 B/格。即使距离场只在局部更新，数组容量仍由全局范围决定。

| 配置范围，分辨率 0.1 m | 总格数 | 上述数组理论容量 |
|---|---:|---:|
| 100 × 100 × 10 m | 1 亿 | 4.66 GiB |
| 500 × 500 × 20 m | 50 亿 | 232.83 GiB |

第二行仅用于估算，已超出代码中 32 位有符号 `int buffer_size` 的范围。以上不含路径、点云和分配器开销。

### 推荐的全局块格式

先按全局分辨率 `r` 和固定地图原点 `O` 计算有符号全局格，块内每轴 16 格。以下是建议的历史格式，独立于[当前 30 m、0.04 m 的点云块](../Localization_ws/src/incremental_map_publisher/config/rolling_map.yaml)。

```text
g = floor((p - O) / r)
b = floorDiv(g, 16)          // 逐轴向负无穷取整
u = g - 16*b                 // 各轴 0..15
i = u.x + 16*(u.y + 16*u.z)
key = (map_uuid, epoch, level, b.x, b.y, b.z)
```

C++ 负整数直接除法向零截断，需单独处理。`g.x=-1` 应落在块 −1 的第 15 格。以半开区间定义所有边界，不能用循环槽号、通信相对坐标或旧的块内舍入键作为全局 ID。对接 ROG 时先统一格心与格边界约定。

| 每个 16³ 混合块 | 大小 | 用途 |
|---|---:|---|
| 2 bit × 4096 | 1024 B | UNKNOWN、FREE、OCCUPIED，第四种编码预留。保留历史分类，不保存完整后验 |
| 可选 1 bit × 4096 | 512 B | 每个空闲格是否至少有一个未知面。方向由邻格还原，不能把这 512 B 当作六方向掩码 |
| 块头、区域摘要、未结任务 | 另计 | 版本、更新时间、已知格数、候选数、区域连接、待重试原因等 |

未观测块不分配。全空闲和全占据块可只写类型和块头，全空闲块外沿仍可能有前沿，应保留候选索引或由邻块重建。混合块用连续位图，**哈希到块，块内直接寻址**。当 `r=0.2 m` 时每块边长 3.2 m。若所有块均按 1536 B 计，4096 个热块净载荷 6 MiB，10 万块净载荷约 146.5 MiB。后一个数字可以落到磁盘。两者均未计内存对象、数据库页、写队列、任务与局部图。

**只用哈希仍会随探索距离增长。** RAM 中只放限额 LRU 热块、有限个区域摘要、当前候选和写入队列。磁盘用 SQLite 等有序索引保存块、任务和区域摘要，给 `frontier_count > 0` 建部分索引。按区域分页读取，避免把所有块键、已完成任务或所有簇间路径常驻内存。对任意大且持续变化的环境，固定总存储和逐格无损恢复无法同时保证。若磁盘也有硬上限，可将远区降采样，保留未完成边界和必要邻域，明确记录失去的精度。

## 4. 从一次局部观测更新全局历史

```text
/cloud_registered + 同时刻雷达原点
           ↓ 一次射线遍历，端点 hit，沿途 miss
局部概率图 → 膨胀、局部距离场、当前避障
           ↓ 有效观测导致的稳定分类增量，带地图版本和批次号
历史块 → 重算受影响的边界面 → 更新区域索引和任务 → 事务提交
           ↑
     滑窗释放、重新载入不产生观测
```

### 4.1 局部融合与历史写入

1. 按点云时间取得世界系雷达原点，校正 IMU 到雷达的外参。已在世界系的点不重复变换。真实回波更新端点，射线穿过格更新空闲证据，量程或窗口截断处不得伪造障碍物。仅使用 [new_PC](../Localization_ws/src/incremental_map_publisher/include/rolling_map/rolling_map_node.hpp#L150) 会丢失重复命中、穿越和清空证据。
2. 本机 ROG 的 [射线缓存](https://github.com/hku-mars/ROG-Map) 具体实现见 [raycastProcess](/home/diffbot/ros1_ws/splineSuper/src/SUPER/rog_map/src/rog_map/prob_map.cpp#L672) 与 [probabilisticMapFromCache](/home/diffbot/ros1_ws/splineSuper/src/SUPER/rog_map/src/rog_map/prob_map.cpp#L550)。设 `L=log(p/(1-p))`，该版本一批内某格有命中就累加 `n_hit × l_hit`，否则累加 `n_miss × l_miss`，并限幅。低于空闲阈值判 FREE，达到占用阈值判 OCCUPIED，中间为不确定。需确认启用射线，旁边的 [示例配置](/home/diffbot/ros1_ws/splineSuper/src/SUPER/super_planner/config/click_smooth_ros1.yaml#L164) 关闭了该选项。
3. 第一版建议历史与局部用同一分辨率，先验证结果。每批按全局格合并最终观测，比较**磁盘或热缓存里的历史旧值**与新值，重复回放同一批不重复扣减。新载入窗口一开始的 UNKNOWN、短时矛盾、临时遮挡都保留历史，只有确认的静态变化或显式修图才允许撤回历史证据。需要完整概率续算时要另存量化 log-odds 或观测统计，2 bit 不能恢复置信度。
4. 若实测磁盘压力大，再考虑分层。例如 0.1 m 局部与 0.2 m 历史对齐，粗格对应 8 个子格。混合区域可保存子格已知掩码和占据掩码，各 8 bit，代替该处的 2 bit 简化表示。保守聚合可要求全部子格确认为空闲才标整格空闲，有稳定占用则保留占用，残留的未知通道在细层判断。按 0.04 m 到 0.2 m 则是 125 个子格，成本不同。若仅存粗分类，细门洞和狭窄缝隙可能丢失，不能承诺精确恢复原来的细前沿。

### 4.2 跨块增量规则

令 `S(g)` 为历史分类，`D` 为六个轴向单位向量。对任务范围内每个格定义

```text
faces(g) = { d ∈ D | S(g) = FREE 且 g+d 在探索范围内 且 S(g+d) = UNKNOWN }
flag(g)  = (faces(g) 非空)
owner(g,d) = block(g)
```

将同批变化先落到工作副本，再做邻域判断，避免逐点更新时制造一闪而过的任务。

```text
Δ = 历史分类真正发生改变的全局格
dirty = Δ ∪ { g+d | g ∈ Δ, d ∈ D }
for g in unique(dirty):
    old_faces = 旧快照计算出的面集合
    new_faces = 新快照计算出的面集合
    更新所属块的位图和候选格数
    对移除、新增和保留的面分别更新任务
commit(历史分类, 位图, 区域摘要, 任务, 批次号)
```

每格是否为候选只依赖自身和六邻域，所以最多重判 `7 × |Δ|` 个候选格，另有读取邻格与聚类成本。只重算本块会让旧块边缘的前沿残留。读取邻块时只需要对应的面层，若做 26 邻域聚类，还要处理棱和角。即使 `flag(g)` 一直为真，朝向也可能改变，应比较面集合。若只需几何候选，直接重写位图即可。

- **Slide out**　按批次交接观测，脏数据已提交或有可靠日志后才释放最后一份副本。局部 `resetCell` 不发历史删除事件。写队列设容量和背压，禁止静默丢失尚未写盘的更新。
- **Slide in**　先查热块，再查磁盘。`UNLOADED` 表示尚未读入，只有完整索引确认从无记录才按 UNKNOWN 处理。读取失败或版本不匹配时延后判断，避免在每个缓存边界冒出新前沿。历史空闲可支持探索决策，当前通行性仍需局部传感器复核。
- **重定位**　固定地图系内的位姿跳变只需重新绑定窗口。地图坐标系发生变化时，使用已知刚体变换统一坐标，或另开地图版本。若历史轨迹发生非刚性校正，单张分类图无法精确反推每次观测，应按子图保存锚点及必要的重建数据。

## 5. 怎样记录 Frontier 的历史状态

几何状态从格子推导，调度状态单独保存。建议用三类磁盘记录，第一版可先完成前两类。

| 记录 | 建议字段 | 生命周期 |
|---|---|---|
| `blocks` | 地图键、块坐标、版本、分类位图、候选位图、候选格数 | 保存已知空间，能重建几何边界 |
| `tasks` | 稳定任务 ID、所属区域、关联边界面片、状态、最近尝试时间、失败原因、重试条件、依赖版本 | 只对未结任务保留详细记录。完成后按需写小型摘要 |
| `regions` | 区域键、待探索数、休眠数、可达入口、连接关系、最近更新版本 | 支持从远处查询，按区域按需载入 |

### 判定与恢复

| 条件 | 调度决定 |
|---|---|
| 发现新的有效面，存在可行观察位置 | `OPEN`，进入候选 |
| 已选择或正在前往 | `ASSIGNED`，保存租约。重启后过期租约释放，重新检查几何 |
| 已到达但仍有未知面 | 更新可见未知量，保留剩余部分，尝试新视点 |
| 没有视点、临时阻挡、代价过高 | `DORMANT`，记录原因，在邻域、连通性变化或重试时间到达后复查 |
| 原未知格获得有效观测 | 关闭对应的旧面，记录已观测或被静态障碍封闭。如出现延续的新面，任务向前推进 |
| 所有相关面都已消失且没有延续 | `RESOLVED`，存完成时间、原因和地图版本即可。旧格本身由历史分类维护 |
| 证据撤销、范围变更或地图纠正 | 按新版本重算，必要时重新开放。历史完成记录不永久屏蔽坐标 |

想回答“哪里还有任务”，只需要分类、索引和未结任务。要回答“上次何时去过、为什么没做完”，追加任务尝试记录。要做完整回放则需保留变更日志并设置归档策略。三者存储成本不同。

**簇会移动、拆分和合并。** 用 `(epoch, g, d)` 标识一个有向面，在块内对候选分连通片，跨块通过边界连接。用面重叠和相邻的新增面匹配新旧任务，质心只作搜索提示。一个簇分成两支时两支分别评估，不能把一支的完成状态复制给另一支。合并时重算剩余面并去重。若连接被删除导致大簇断裂，要复查受影响连通分量，不能用六邻域的局部重判上限估计整次聚类代价。

**从远处选回访点。** 先从区域索引筛出仍有可达候选的区域，按粗连通图估计回访代价，再为少量优先区域加载块和生成视点。一个区域内若被墙隔开，应分开记录连通分量和入口。FUEL 的[簇间路径与代价维护](https://github.com/HKUST-Aerial-Robotics/FUEL/blob/main/fuel_planner/active_perception/src/frontier_finder.cpp#L240-L294) 可在小候选集内使用，全局避免保存所有簇对。当前窗口没有前沿时仍需查远处及到期的休眠任务。索引尚未更新、历史读取失败或仅剩不可达任务时，分别报告等待同步、数据异常或存在未解区域。

### 更省空间的第一版

先不建完整任务表。将有效面默认视为 `OPEN`，仅给暂缓、已分配等例外状态建立稀疏记录，以 `(地图版本, g, d)` 为键。面消失后删除对应的例外，完成原因如需要可另记归档。若面重新出现，默认重新参与评估。这样不需要为每个正常候选分配一个对象，也不用将每个消失的前沿永久存成黑名单。后续簇级调度可在此基础上增加稳定任务 ID。

## 6. 哈希查询与 raycast 的关系

省掉全局第二遍射线遍历最直接的办法是复用局部融合输出。范围以局部实际处理的观测为准，局部裁掉的远端没有历史证据。哈希可把同批变化按块聚合，减少重复载入、位图写入和前沿复查。命中哈希仅说明块存在，不能推出整条射线已知，也不能据此跳过新障碍、开门或清空观测。

[FUEL 在同批内标记端点](https://github.com/HKUST-Aerial-Robotics/FUEL/blob/main/fuel_planner/plan_env/src/sdf_map.cpp#L241-L320)，避免对相同端点格重复遍历。对本机 [录包](/home/diffbot/ros1_ws/bags/2026-09-08-10-27-37.bag) 的 `/cloud_registered` 做了独立端点统计。共 406 帧、12,171,750 个有限 XYZ 点，按世界原点逐帧计算 `unique(floor(p/r))` 再求和。

| 端点体素边长 | 帧内去重后累计候选数 | 相比原始点数减少 |
|---|---:|---:|
| 0.04 m | 12,153,084 | 0.15% |
| 0.10 m | 9,555,706 | 21.49% |
| 0.20 m | 6,169,303 | 49.31% |

这是每格选一条候选射线的数量估计。录包没有配对的 `/Odometry` 用于本次射线验证，同格端点的实际穿越路径也可能不同。没有测出相同百分比的耗时收益，不能直接改变 ROG 的命中次数权重。相邻工程的 [BlockMap 统计](/home/diffbot/ros1_ws/Exploration/docs/block_map_profile.md) 有 74.39% 帧内重复体素访问，另一份 [森林对照](/home/diffbot/ros1_ws/ripneon_ws/results_block_skip/REPORT.md) 中 2³ 饱和自由块跳过减少 32.17% 细格访问，更新均值却从 20.408 ms 增至 24.979 ms。两个场景均不能代表本节点性能。优化时应同时比较前沿集合差异、自由空间覆盖、地图更新 P95 和写盘积压。

## 7. 离线验证与落地顺序

在 `diff_core` 根目录运行，依赖 Python 3 标准库，使用临时 SQLite 文件。

```bash
python3 src/Mapping_ws/analysis/frontier_memory_check.py
```

[检查脚本](analysis/frontier_memory_check.py) 每批关闭数据库并清空工作页，再重开查询。对照端用独立的全量字典遍历所有空闲格，检查候选集合和块计数。测试通过 10 批确定性用例与 100 批固定种子随机更新。

| 观测或事件 | 重新打开后候选格的 x 坐标，初始 y=z=8 |
|---|---|
| 两处边界横跨正、负块坐标 | −17、15 |
| 全部换出，无观测 | −17、15 |
| 16 变空闲，边界向前移动 | −17、16 |
| 17 被墙封闭，再次换出重开 | −17 |
| 显式撤销 16 的历史证据 | −17、15 |

另测同一格的 +x、+y 两个出口。暂缓 +y 后封闭 +x，+y 的暂缓原因仍在。观测 +y 后旧例外被移除，再次开放时不会继承失效的暂缓状态。原型按需打开工作页，测试对照端会全量枚举。它没有实现真实 ROS 滑窗、LRU 容量控制、聚类规划、异常掉电或飞行时序验证。

建议先在局部概率融合提交处增加带全局格坐标的观测增量，接入独立历史目录，复用现有点云发布接口。接着完成跨块更新和待探索查询，拿同一批输入对照稠密小地图。最后才调整分辨率、冷热缓存和射线优化。长距离往返验收时重点测峰值 RSS 是否随缓存额度稳定、重启前后未结任务是否相同、回访时假前沿和遗漏前沿各有多少。
