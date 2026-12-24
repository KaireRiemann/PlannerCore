# 多视点前沿的全局分块历史

一个几何前沿是从已确认自由格指向相邻未知格的有向面。探索过程中额外保存两件事，即这个面已经从哪些位置观测过，以及当前是否暂缓探索。几何边界仍由占据历史恢复，任务休眠不能改变通行性。

## 直接使用

在 Noetic 容器中从 diff_core 编译，选用同一文件可以跨进程恢复。普通森林交互实验可使用下面的命令。

```bash
cd /root/ws/diff_core
source /opt/ros/noetic/setup.bash
catkin_make -j4 -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
mkdir -p "$HOME/mapping_runs"
roslaunch boundary_mapping forest_live.launch beam_observation:=true fine_grid:=true \
    database:="$HOME/mapping_runs/forest-views.sqlite"
```

按 Ctrl+C 停止后重新运行最后一条命令。默认森林 launch 为每次运行生成新文件名，`:memory:` 也不支持跨进程恢复。普通森林和专项实验应使用不同文件。独立建图用 `mapping.launch` 并显式设置稳定的 `map_id`。禁止同时启动两个写者操作同一库。

只有世界坐标系、原点、分辨率、传感器安装和任务语义保持一致时才能复用。地图标识和分辨率由已有元数据检查。视点策略、盲区、量程、收益深度与任务域写入 `meta` 第 2 项，启用旁路时若不匹配会拒绝启动，请使用原策略或另建数据库。缓存容量独立可调。设备、外参或重定位导致的坐标系改变需由操作者使用新的地图标识和文件，系统不会自动做跨图配准。

## 数据组织

|所在层|长期保存的内容|作用|
|---|---|---|
|`blocks`|16³ 世界块的占据边界编码、几何面总数 `nf`|恢复 Free、Occupied、Unknown 和原始六向面|
|`attempts`|已有尝试次数与重试时刻|暂缓重试，独立于覆盖率|
|`frontier_views`|有观测证据的块，每块一条无 rowid 的稀疏 BLOB|恢复独立视点、子面覆盖和休眠|
|窗口缓存（内存）|仅 `frontier_cache_faces` 预算内的解码页|减少重复查询，随滑窗释放|

[表结构和事务](src/boundary_mapping/mapping/global_history_map/history_storage.cpp)兼容原有几何库，首次打开仅增表。旧库中已经丢失的视点无法追溯。没有观测的面无需占据磁盘行。暂时遮挡、单帧收益和逐束原始数据都不归档。

面用自由侧的世界块号和局部编号共同定位。对每个轴做向下整除，块内坐标在 [0,16) 内。即使邻格在另一个块，所有权仍属于自由侧。

```text
block = floor(cell / 16)
local = cell − 16 × block
face_id = ((local_x + 16 × local_y) × 16 + local_z) × 6 + direction
```

编号范围 0–24575，方向依次是 −X、+X、−Y、+Y、−Z、+Z。例如自由格 (−1,0,−1) 的 +X 面归块 (−1,0,−1)，邻居 (0,0,−1) 成为已知格时，事务删除自由侧块内的这条记录，同格 +Z 面可继续保留。

[观测块编码](src/boundary_mapping/mapping/global_history_map/view_codec.cpp)采用小端格式。头部 5 字节，包含版本与视点字典长度。相同雷达位置在每个块内只保存一次，每个位置 3 个双精度坐标，共 24 字节。面记录为 2 字节局部编号、1 字节标志及视点引用。引用把字典下标与四位覆盖掩码合成变长整数，前 8 个视点的每个引用只需 1 字节。每个面至多 8 个视点。保留双精度可避免视差临界值因量化在重开后改变。

当至少 3 个等距编号的面拥有完全相同的休眠位、有序视点和覆盖掩码时，记录一次开始编号、数量、步长和公共证据。局部某一面变化后自动拆段。无规则记录仍然逐面编码。编码复杂度取决于脏块内的面和视点数，单面变化仍需重编码所属页。

## 滑窗与一致性

1. **融合与失效**　原有概率更新先运行。历史索引只重算分类变化列及相邻列。每个法向使用 `old_mask & ~new_mask` 提取消失的面。即使两个面一增一减、总数不变，旧证据仍会被删。几何、重试和对应观测删除同事务提交，回滚不推进代号。关闭球坐标分支时，已有的历史观测仍随几何失效。
2. **滑出**　[FrontierSession](src/boundary_mapping/mapping/map_manager/frontier_session.cpp) 使用世界块号，已确认的变更按评估批次写入。滑出只释放热缓存，环形槽复用不触发 Unknown 更新和磁盘删除。若旧帧稍后返回，仍按原世界块写入，不占用新窗口缓存。
3. **重叠与滑入**　窗口和几何失效代号都未改变时直接返回。滑动或有失效时，仅遍历当前缓存的块，保留交集，按失效列表删除记录。新进入的块直到出现待评价的前沿才读表。不把换入的已知格计为新的信息增益。只要观察位置、掩码和休眠状态不变，就不写观测页。
4. **后台与单写者**　[BeamMonitor](src/boundary_mapping/io/ros1/beam_monitor.cpp) 在后台完成配准、求交和增益测量。ROS 主队列在扫描回调和 10 ms 墙钟定时器中合并结果，先提交脏页再发布。进程正常退出时收尾。队列保留最近 6 批，过载可丢弃旧批次。近 6 次发生面删除的几何提交保留块内失效编号。若排队期间同址面先消失又再生，旧测量无法复活原记录。超出日志范围时保守丢弃过期面并重载缓存。
5. **恢复**　用 [Evaluator](src/boundary_mapping/mapping/frontier_manager/evaluation/assessment.cpp) 从视点和掩码重算合格视点数及重复覆盖率。新回波、命中风险、遮挡或超过阈值的实际收益可以唤醒。几何面消失直接终止这条身份。进程重启后第一帧建立时间基准，后续配对帧才有评价输出。

每个已合并批次只有变化页进入同一个观测事务。几何更新和异步追加观测分属两个提交，异常掉电可能丢失尚在队列的最后几批证据。删除失效面不依赖后台返回。SQLite 使用 WAL 和 FULL 同步。主线程有提交开销，额外峰值还包括本帧分组、未提交脏页、解码缓冲、异步快照及失效日志。`frontier_cache_faces` 默认 32768，仅限定跨帧驻留面数。预算不足的页在当前批次处理后释放，数据库内的记录不受此上限约束。

### 查询契约

- `History::pending(cursor, limit)` 继续按几何面数分页，可包含全休眠块。
- `History::candidates(block)` 恢复全部几何候选和重试信息，适合显示或完整性核对。
- `History::ready(block, now)` 排除仍在重试期或已休眠的面，滑窗外也能用。需要再由规划层做任务域、可达性和避障检查。它没有逐帧遮挡信息。
- `ViewStore::load(block)` 按主键返回单块完整记录，配合 `faceId(cell, direction)` 可读取历史覆盖。以上为建图包内部线程受限的 API。当前规划器还没有全局探索调度服务。
- `frontier_assessment`、`frontier_active` 和 `frontier_dormant` 仍发布局部评估。原有几何 Frontier 图层不会因休眠而删面。

## 验证

### 独立进程恢复

[原始 MARSIM 实验](BEAM_FRONTIER.md) 的 80 帧在重新编译后再次录制。逐帧和逐面 CSV 与持久化前一致，最终 6 个几何块与仅用 XYZ 的独立回放逐字段相同。用 SQLite 在线备份接口复制关库后的数据，另起一个 master 和建图进程，注入空点云及朝下的无测距样本，再平移 40 m 完全滑出窗口并返回。此处测试数据库与窗口语义，离散位移不代表飞行动作。

|阶段|可见有向面|休眠面|逐面检查|
|---|---:|---:|---|
|原进程结束|1,520|114|记录中心、方向、合格视点数、覆盖率及休眠位|
|重启恢复|1,520|114|全部一致|
|移出 40 m|0|0|无旧槽残留|
|原点回访|1,520|114|全部一致，几何和观测页内容均未变化|

合格视点数分别为 0、1、2、3 的面有 680、419、307、114 个。零个合格视点的面也可能具有部分覆盖。[实验数据](results/beams/reopen.json)中 4 个观测块共 4,150 字节有效载荷，未做重复段压缩时为 4,512 字节。SQLite 文件从对照的 28 KiB 增至 44 KiB，页分配使得这一小样本压缩前后的文件长度相同。大小比较以关库文件为准，不包含运行中 WAL。

```bash
# 已在 Noetic 容器内加载 diff_core 的 devel/setup.bash
run_dir=$(mktemp -d)/beams
xvfb-run -a python3 -B src/Planner_ws/analysis/run_beam_demo.py "$run_dir"
python3 -B src/Planner_ws/analysis/frontier_reopen.py "$run_dir" "$run_dir/reopen"
(cd build && ctest --output-on-failure)
```

### 大范围存储对照

[合成实验](src/boundary_mapping/tests/frontier_scale.cpp)固定几何 LRU 为 8 块，沿 X 每次移动一块，窗口长 3 块。每块一个 16×16 的平面，向 +Z 注入 3 个独立视点的相同覆盖，随后重复第三次观测。每个块只有三次逻辑观测写入。两组独立进程运行相同的几何提交，测量整个测试进程的 Linux 峰值 RSS，包含 SQLite 缓存。结束时重开首尾页检查状态。

|历史块|历史观测面|最终驻留面|仅几何库|含观测库|仅几何峰值 RSS|含观测峰值 RSS|
|---:|---:|---:|---:|---:|---:|---:|
|64|16,384|512|28 KiB|36 KiB|5,420 KiB|6,028 KiB|
|1,024|262,144|512|60 KiB|172 KiB|5,596 KiB|6,168 KiB|
|4,096|1,048,576|512|144 KiB|600 KiB|5,404 KiB|6,388 KiB|

[优化前](results/beams/scale_before.csv)与[优化后](results/beams/scale_after.csv)的文件长度分别为 19,316,736 和 614,400 字节（4,096 块，含几何）。相同平面十分适合等距压缩。相邻面的视点变化频繁、掩码细碎时，字典和逐面记录会占用更多空间，不能用该比值推算真实森林任务。与仅几何组相比，最后一组额外占用 456 KiB 文件空间，进程峰值 RSS 相差 984 KiB。该组总运行时间从 2.81 s 增至 9.34 s，含 12,288 次额外的观测提交和关库，用时为单次样本，不能当作机载帧延迟。

```bash
# 在宿主机 diff_core 根目录执行，每组使用独立的新文件
out=$(mktemp -d)
cmake -S src/Planner_ws/src/boundary_mapping -B "$out/build" -DMAPPING_ROS=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build "$out/build" --target frontier_scale -j4
for count in 64 1024 4096; do
    for mode in geometry views; do
        "$out/build/frontier_scale" "$out/$mode-$count.sqlite" "$count" "$mode"
    done
done
```

## 工程边界

当前实现适合单机、固定世界系的重复探索实验。多视点休眠只能降低重复探索的优先级。缺少有效位姿时不累计证据，未产生回波的障碍物仍无法被雷达单独确认。暂未设置按时间自动复查的长期休眠期限。需要变化环境下重新调度、跨会话坐标修正或多机并发写入时，需要另外定义地图代际及冲突处理策略。全局块级可调度数量索引、移动视点真实录包的写放大和机载 P95/P99 回调延迟也仍需验证。
