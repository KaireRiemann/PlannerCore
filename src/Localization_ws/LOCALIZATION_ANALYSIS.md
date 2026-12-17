# Localization_ws 定位、重定位与栅格地图接口分析

本文以 `diff_core/src/Localization_ws/src` 中可编辑的 ROS1 源码和 launch 默认值为准。没有把同级的其他工作空间、历史压缩包或已编译程序当成当前运行配置。下文行号对应本次检查的源码。第 7 节记录了本机独立运行的 PCL、ikd-Tree 和 FastGICP 测试。

**给栅格建图的首选输入是同一帧的 `/cloud_registered` 和 `/Odometry`。** 前者的点已在 `world` 中，后者给出帧末 IMU 位姿。若需要更密的障碍物表面，可以比较 `/cloud_registered_no_point_filter`。两路点云共享同一次定位结果，不能当成两组独立观测。

## 1. 启动入口和数据流

```text
MID-360 → livox_ros_driver2 → /livox/lidar
外部飞控 → MAVROS → /mavros/imu/data
带图模式额外输入 → origin.pcd + 上述传感器 → initial_align → /initial_odom_for_lio

fastlio_mapping
  ├─ IMU 预测、逐点去畸变
  ├─ ikd-Tree 找邻域、点到面迭代更新
  ├─ /Odometry、/PoseStamped、world → body
  ├─ /cloud_registered、/cloud_registered_no_point_filter
  └─ 增量维护定位地图，退出时可写 new.pcd

/cloud_registered + /Odometry → rolling_map_publisher → 新占用点、通信栅格、分块文件
/mavros/imu/data  + /Odometry → ekf_quat              → 高频位姿和速度
```

图中最后两行是可独立启动的下游。滚动地图的默认订阅没有经过第二层 EKF，第二层也不把结果发回 FAST-LIO。建图与带地图定位使用同一个 `fastlio_mapping` 程序。

| 模块或入口 | 运行职责与生效条件 |
|---|---|
| [雷达驱动入口](src/FAST_LIO/launch/lidar.launch) | 启动 `livox_ros_driver2_node`，默认单话题、CustomMsg、10 Hz、`livox_frame`。驱动也可以提供 `/livox/imu`，当前配置选择飞控侧的 MAVROS IMU。工作空间内没有启动 MAVROS 的节点。 |
| [新环境建图](src/FAST_LIO/launch/mapping_mid360.launch) | 加载 [mid360.yaml](src/FAST_LIO/config/mid360.yaml) 和超时参数。默认不读 PCD，允许增量建图。 |
| [带图定位](src/FAST_LIO/launch/odom_mid360_with_map.launch) | 将 `wxx/initial_map_from_pcd` 置真，单独读图建树，等待初始位姿。默认仍然允许增量插点。 |
| [初始配准](src/FAST_LIO/launch/initial_align.launch) | 需单独提供该节点或等价初始位姿源。带图 launch 没有自动包含它。[initial_map_publisher](src/FAST_LIO/src/initial_map_publisher.cpp) 只负责将旧图以 1 Hz 发到 `/initial_map` 供查看。 |
| [独立 EKF](src/ekf_quat_pose/CMakeLists.txt#L31) | 目录名 `ekf_quat_pose`，ROS 包名 `ekf_quat`。两个 launch 是不同参数方案，见第 5 节。 |
| [滚动地图](src/incremental_map_publisher/launch/rolling_map_publisher.launch) | 在线栅格去重、滚动存取、通信打包。[map_files_publisher](src/incremental_map_publisher/src/map_files_publisher.cpp) 另行读取分块文件并循环发 `/map_PC`。 |
| 辅助工具 | [cpu_monitor](src/FAST_LIO/src/cpu_monitor.cpp) 默认以 10 Hz 发布 `/cpu_usage`，采用 15 点滑动平均。[bag_to_las_converter](src/FAST_LIO/scripts/bag_to_las_converter.py) 离线导出 LAS。[imu_add_noise](src/ekf_quat_pose/src/imu_add_noise.cpp) 用于加速度加噪测试。RViz、Log 和这些工具不提供滤波观测。 |

各 launch 默认在根命名空间加载多项同名全局参数。例如初始配准与带图定位分别写入 `point_filter_num=2/6`，重新加载 `mid360.yaml` 还会把读图开关写回 false。节点在启动时取值，合并 launch 或并发启动时需核对各进程读到的配置。归档 `location.zip` 中旧版 `mid360.yaml` 选择的是 `/livox/imu`，与当前源码不同。

## 2. 跟着一帧 MID-360 点云走

### 2.1 时钟与筛点

1. [驱动组帧](src/livox_ros_driver2/src/comm/pub_handler.cpp#L118) 用包时间和点间隔构造点时刻，减去帧基准得到纳秒偏移。[CustomMsg](src/livox_ros_driver2/src/lddc.cpp#L348) 保留帧头、点数、XYZ、反射率、线号、tag 和 `offset_time`。点云时间函数在 PTP 情形使用设备时间，其他情形取主机高精度时钟。飞控时间和这套时钟是否一致需要用数据核对。
2. [预处理](src/FAST_LIO/src/preprocess.cpp#L171) 走 `AVIA=1` 对应的 Livox 分支。关闭显式边线、平面特征提取，从下标 1 开始，保留 `line < 4`、`tag & 0x30` 为 `0x00` 或 `0x10` 的点，排除相邻近重复坐标和距离 ≤ 0.5 m 的点。反射率存入 `intensity`，`offset_time / 10⁶` 存入 `curvature`，单位为毫秒。这个字段在预处理期间用作时间。该分支没有在这里按 6 抽点。
3. [两路回调与同步](src/FAST_LIO/src/laserMapping.cpp#L340) 分别缓存雷达帧、帧首时间、IMU。`sync_packages` 取帧首时间加最后一个保留点的相对秒数作为帧末。点数 ≤ 1 或时长不到历史均值一半时用历史均值。先估计帧末，去畸变时才排序，因此这里依赖输入点的时间顺序。
4. 最新 IMU 时间达到帧末才取出截至该时刻的样本，帧末之后的样本留在队列。`time_sync_en=false`、`time_offset_lidar_to_imu=0`，仍然会按时间组包。组包不能校正未知的设备时钟差。固定补偿的符号是 `t_IMU_used = t_IMU_msg − time_offset_lidar_to_imu`。

### 2.2 初始化与去畸变

[主循环](src/FAST_LIO/src/laserMapping.cpp#L1229) 跳过首个同步包并记录时间。[IMU_init](src/FAST_LIO/src/IMU_Processing.hpp#L179) 累积约 50 个 IMU 样本，计算加速度和角速度均值。按 200 Hz 估算约 0.25 s，实际按整包处理。新建图时把平均加速度对齐世界 +Z，重力沿 −Z，以平均角速度初始化陀螺零偏。重力能确定倾斜，单靠重力无法确定绝对航向。没有独立静止判定，启动阶段运动会污染初值。带图模式直接采用外部初始位姿，仍统计 IMU 均值。

定义 `T_AB` 把 B 系坐标变到 A 系，W 是 world，I 是估计器 IMU（发布为 body），L 是雷达。[外参](src/FAST_LIO/config/mid360.yaml#L8) 是 `p_I = R_IL p_L + t_IL`，旋转约为绕 Y 轴 +15°，平移为 (0.02268, −0.02329, 0.06687) m。驱动 JSON 外参为零，预处理 `wxx/Lidar_wrt_Body_*` 是单位变换，估计器使用 `mapping/extrinsic_*`，关闭在线外参估计。注释提及的 `extrinsics.yaml` 在这组启动文件中没有加载。

[UndistortPcl](src/FAST_LIO/src/IMU_Processing.hpp#L243) 先补入上一帧末的 IMU 样本，按点时间排序。对相邻 IMU 取均值，加速度乘 `9.81 / ‖mean_acc‖`，逐段预测状态与协方差，保存姿态、位置、速度、去偏角速度和世界系加速度，最后预测到帧末。随后倒序遍历点，用角速度指数映射和 `p + vΔt + ½aΔt²` 恢复各点采样时的运动。

```text
某点采样于 i，帧末为 e
去畸变       p_Le = T_IL⁻¹ T_WI(e,预测)⁻¹ T_WI(i,预测) T_IL p_Li
修正后发布   p_W  = T_WI(e,更新后) T_IL p_Le
```

前一步补偿扫描期间机体的旋转和平移，后一步用同一帧末的修正位姿把点投到世界系。帧内轨迹来自 IMU 预测，激光更新后没有再重算整段轨迹。该操作假设环境点静止，不能消除运动物体的拖影。

### 2.3 一帧点云分成三种密度

关键在 [抽点与指针交换](src/FAST_LIO/src/laserMapping.cpp#L1272)。先将去畸变点每 6 个取 1 个，再交换两份指针。以下按单独启动默认 mapping launch 解释。

| 数据 | 是否去畸变 | 额外处理与用途 |
|---|---|---|
| `feats_undistort_no_point_filter` → `/cloud_registered_no_point_filter` | 是 | 保留全部通过预处理的点，转 world。名称中的 no_point_filter 只指跳过后面的间隔抽点。 |
| `feats_undistort` → `/cloud_registered` | 是 | 每 6 个取 1 个。`dense_publish_en=true` 从这里发布，保留约 1/6，未经过下一步 0.2 m 体素化。 |
| `feats_down_body` | 是 | 对抽点结果做 0.2 m PCL VoxelGrid，用体素质心做配准和增量插图候选。`dense_publish_en=false` 时常规世界点云也从这里生成。 |

[世界系发布](src/FAST_LIO/src/laserMapping.cpp#L610) 重新构造点，只显式写 XYZ 和 intensity，不能从发布云的 normal 或 curvature 恢复原始法线或点时间。两路世界云和 [位姿、TF](src/FAST_LIO/src/laserMapping.cpp#L742) 共用 `lidar_end_time`。`/cloud_registered_body` 默认关闭，开启时是 IMU 系的抽点云。`/Laser_map`、`/cloud_effected` 和 `/path` 的发布调用被注释，`/DebugOdometry` 当前只填了帧头。

## 3. ikd-Tree 保存什么，为什么适合定位

[节点定义](src/FAST_LIO/include/ikd-Tree/ikd_Tree.h#L59) 是支持增量修改的三维 k-d 二叉树。每个节点保存一个世界系地图点、划分轴、左右子树和父指针、子树 XYZ 包围盒、总点数、失效点数、删除及延迟下传标志。树中存的是离散点。用于匹配的局部平面在查询之后临时拟合，滤波器状态和下游占用格另外存储。

| 操作 | 本项目实现 | 带来的作用 |
|---|---|---|
| [BuildTree](src/FAST_LIO/include/ikd-Tree/ikd_Tree.cpp#L679) | 在 XYZ 中选跨度最大的轴，取中位点，递归划分左右子树。无图时首个体素化后大于 5 点的有效帧用来建树并跳过更新，带图时用 PCD 中所有有限点建树。 | 初始树较均衡，可快速缩小搜索区域。 |
| [Nearest_Search](src/FAST_LIO/include/ikd-Tree/ikd_Tree.cpp#L1073) | 用点到包围盒的最小平方距离剪枝，优先搜索更近的子树，用最大堆保留当前最好的 k 个点，跳过删除项。 | 大量点的局部查询通常不需要逐个扫描全图。开销受点分布和树形影响。 |
| [Add_Points](src/FAST_LIO/include/ikd-Tree/ikd_Tree.cpp#L478) | 开启降采样时比较同体素候选，优先保留最接近体素中心的实际点。另有关闭降采样的插入分支。 | 只增改涉及区域，可抑制重复扫描造成的密度膨胀。与 PCL 质心滤波有区别。 |
| [盒删除](src/FAST_LIO/include/ikd-Tree/ikd_Tree.cpp#L632) | 支持点和整片区域的逻辑删除，延迟下传标记，重建时清理无效节点。 | 地图窗口移动时可整块移除过期区域。 |
| [重建条件](src/FAST_LIO/include/ikd-Tree/ikd_Tree.cpp#L1346) 与 [后台重建](src/FAST_LIO/include/ikd-Tree/ikd_Tree.cpp#L230) | 默认子树超过 10 点后，删除占比超过 0.5 或子树分割比例越出 [0.4, 0.6] 可触发重建。小子树直接重建，≥ 1500 点可提交后台线程，记录并回放重建期间的操作，再替换子树。 | 避免每帧重建全图，降低树退化导致的耗时。代价是额外的索引、日志、锁和临时内存。 |

[窗口移动](src/FAST_LIO/src/laserMapping.cpp#L269) 以初始雷达位置建立边长 1000 m 的立方体，接近边界 1.5 × 100 = 150 m 时沿相应轴移动 315 m，删除退出窗口的薄片。`det_range=100` 在这里用于窗口判断，不能当作逐点 100 m 硬裁剪。窗口移动独立于 `map_incremental`，关闭增量插点也不会关闭窗口删除。

[增量建图](src/FAST_LIO/src/laserMapping.cpp#L533) 使用更新后的位姿再投影降采样点，以 0.2 m 地图体素中心和已查近邻做预筛，分两批调用 `Add_Points(..., true/false)`。它遍历所有降采样点，并未限定为参与滤波的内点。因此匹配质量差时，插入错误点会影响下一帧的参照物。树能加速找对应关系，无法独立判断当前定位是否可信。

## 4. FAST-LIO 内部怎样修正误差

### 4.1 IMU 预测

[状态与动力学](src/FAST_LIO/include/use-ikfom.hpp#L12) 使用 IKFoM 迭代误差状态卡尔曼滤波。误差状态共 23 维，顺序为位置 3、姿态 3、雷达到 IMU 的外参旋转 3 和平移 3、速度 3、陀螺零偏 3、加速度计零偏 3、重力方向 2。姿态在 SO(3) 上更新，重力方向在球面 S² 上更新。动力学中重力用三分量表示，局部误差只有两个自由度。

```text
ṗ = v
Ṙ = R [ω测量 − bg]×
v̇ = R (a归一化 − ba) + g
P⁻ = F P Fᵀ + G Q Gᵀ       （F、G 表示离散化后的雅可比）
```

[预测代码](src/FAST_LIO/include/IKFoM_toolkit/esekfom/esekfom.hpp#L291) 通过状态雅可比传播不确定性。过程噪声为陀螺、加速度和两种零偏的随机游走，共 12 维。配置对角项依次为 0.1、0.1、0.0001、0.0001，各重复三个轴。IMU 消息只取角速度和线加速度，未直接融合消息自带的姿态四元数。IMU 积分可以在两帧激光之间预测运动，但残余零偏和姿态误差会积累到位置上。

### 4.2 激光提供点到面的观测

[h_share_model](src/FAST_LIO/src/laserMapping.cpp#L797) 在滤波迭代内计算几何观测。对一个帧末雷达点 `p_L` 执行以下步骤。

1. 用当前候选状态投影 `p_W = R_WI (R_IL p_L + t_IL) + p_WI`。
2. 需要重匹配时从树取 5 个最近点。数量不足或第 5 近邻的**平方距离**大于 5 m² 就舍弃，距离上限约 2.24 m。
3. [esti_plane](src/FAST_LIO/include/common_lib.h#L232) 用 QR 最小二乘拟合并归一化平面 `nᵀx + d = 0`，要求每个近邻到该平面的距离不超过 0.1 m。
4. 有符号残差 `r = nᵀp_W + d`。保留 `1 − 0.9 |r| / √‖p_L‖ > 0.9` 的点。这里 0.1 m 是对拟合邻域的检查，当前扫描点另用距离相关评分筛选。
5. 将 `−r` 作为一维观测创新，堆叠每个有效点的雅可比。令 `p_I = R_IL p_L + t_IL`，关闭外参估计时每行显式 12 列为 `[nᵀ, (p_I × R_WIᵀn)ᵀ, 0₃, 0₃]`。速度、零偏和重力方向通过预测产生的交叉协方差获得间接修正。

例如一面世界坐标 `x=5 m` 的墙，若法向取 +X，预测点落在 `x=5.08 m`，该点形成 +8 cm 残差。滤波器结合所有有效点和 IMU 预测协方差，调整位置与姿态。单个点不能决定整帧的位姿改变量。只有一面墙时，沿墙移动对残差影响小。地面、不同朝向的立面共同出现，能约束更多运动方向。

### 4.3 迭代更新与边界

[update_iterated_dyn_share_modified](src/FAST_LIO/include/IKFoM_toolkit/esekfom/esekfom.hpp#L1631) 保存本帧 IMU 先验，围绕候选状态重线性化。将完整误差空间的雅可比记为 H，`δ` 表示候选状态相对先验的局部差，省略流形切空间变换后可理解为

```text
K = P⁻ Hᵀ (H P⁻ Hᵀ + R)⁻¹
Δ = K (−r) + (K H − I) δ
x ← x ⊞ Δ
```

代码使用激光噪声标量 `LASER_POINT_COV=0.001`。有效点多时对 `HᵀH` 做累加，在状态维度求解，避免对与点数同阶的大矩阵求逆。迭代间复用同一先验，必要时重新查询近邻，退出时更新协方差。这里点到面几何误差直接进入滤波器，FastGICP 仅用于第 6 节的启动配准。

默认 `max_iteration=4`、`max_icp_times=2`，各分量增量判据为 0.001。代码循环从 `i=-1` 到 `3`，最多调用 5 次观测模型，累计两次满足小增量条件可提前结束。`/LioDebug` 的 `sum_iteration=i+1`、`icp_iteration=t` 分别记录循环索引加一和达到小增量条件的次数，不能直接当作近邻搜索次数。

去畸变处理帧内运动，局部几何更新抑制短期积分漂移，旧地图提供已有坐标参照。工作空间中未见持续回环检测、位姿图优化或对已发给栅格端的历史点云回溯修改。无图起步的 world 是启动时建立的局部世界系，不能仅凭名称推断有全球绝对定位。

## 5. 独立 ekf_quat 融合的数据与延迟处理

| 对比项 | FAST-LIO 内部 | 独立 ekf_quat |
|---|---|---|
| 预测输入 | MAVROS 角速度、线加速度 | 默认重复使用同一条 IMU 流 |
| 校正观测 | 本帧点对地图局部平面的距离 | `/Odometry.pose.pose` 的位置、四元数 |
| 状态 | 23 维误差，含外参和重力方向 | 16 个名义状态分量、15 维误差，固定重力 (0,0,−9.8) |
| 对外作用 | 帧末位姿、TF、配准点云、更新定位地图 | IMU 频率的位置、姿态和速度估计，补偿低频位姿的到达延迟 |

[实际节点](src/ekf_quat_pose/src/ekf_node_vio_timesync_with_acc_pub.cpp#L1080) 的函数名沿用 VIO，launch 把 `~bodyodometry` 重映射到 `/Odometry`。未使用激光原始点、LIO 的速度或协方差，也没有把 GPS、相机、磁力计、测距或 `gt_` 真值作为这一条更新的观测。两层共享 IMU，LIO 位姿误差与第二层预测可能相关。第二层主要提供更密的时间输出，不能把两者视为独立测量并据此认定绝对精度提高。

1. [位姿换算](src/ekf_quat_pose/src/ekf_node_vio_timesync_with_acc_pub.cpp#L473) 使用 `R_WI = R_Wr R_ri⁻¹`、`p_WI = p_Wr − R_WI t_ri`。第一条里程计设定初始位置和姿态。名义状态是 `[p, q(wxyz), v, bg, ba]`，姿态误差用 3 维小旋转，速度与零偏初始为零。
2. [IMU 回调](src/ekf_quat_pose/src/ekf_node_vio_timesync_with_acc_pub.cpp#L283) 先按 `rotation_imu` 旋转，线加速度另乘 `scale_g`。当前两套配置均为单位阵和 1。用实测时间差，去偏后积分位置、速度和四元数，同时传播 15×15 协方差。过程噪声 Qt 为 6×6，未另给两个零偏独立的随机游走噪声。
3. [历史缓存](src/ekf_quat_pose/src/ekf_node_vio_timesync_with_acc_pub.cpp#L127) 在传播前保存状态、协方差和对应 IMU，最多 100 条。按 200 Hz 折算约 0.5 s，选取时还会弹出更早记录。`TimeSync=1` 时，迟到的里程计按消息时间找最近 IMU 样本，恢复并传播到所选样本，未对任意时刻做严格插值。
4. [时间对齐后的更新](src/ekf_quat_pose/src/ekf_node_vio_timesync_with_acc_pub.cpp#L803) 采用 6 维创新 `[p_obs − p_pred, Log(R_predᵀ R_obs)]`，通过固定 Rt 和协方差计算增益，`boxplus` 将误差注入位置、姿态、速度、零偏。再用后续缓存 IMU 重新传播到最新时刻。`RePub=0`，重传播期间不逐条重发历史结果。
5. [主输出](src/ekf_quat_pose/src/ekf_node_vio_timesync_with_acc_pub.cpp#L1203) 对位置增加二阶低通，假定采样 200 Hz，默认截止 20 Hz。姿态和速度未经过这一位置滤波。收到初始里程计后前 1000 次主发布调用被抑制，若 200 Hz 则约 5 s。`ahead_ekf_odom` 额外预测 10 ms 却沿用当前 IMU 时间戳，`cam_ekf_odom` 发布换算后的观测。`acc_filtered` 的调用被注释。

| 启动方案 | 主输出 | `t_ri` 米 | Qt 对角参数（角速度、加速度） | Rt 对角参数（位置、横滚俯仰、航向） |
|---|---|---|---|---|
| [ekf_quat_lidar](src/ekf_quat_pose/launch/ekf_quat_lidar.launch) | `/ekf_quat/ekf_odom` | (0,0,0.08) | 0.1、3.0 | 0.02、0.01、0.01 |
| [ekf_quat_lidar_mavros](src/ekf_quat_pose/launch/ekf_quat_lidar_mavros.launch) | `/ekf/ekf_odom` | (0,0,0) | 0.05、0.60 | 0.01、0.01、0.01 |

两个 launch 都订阅 MAVROS。FAST-LIO 已发布 IMU 原点位姿，若独立 EKF 的目标也为同一原点，应优先核对零平移配置。第一套会再减掉随姿态旋转的 8 cm 杆臂，水平时相当于向下 2 个 4 cm 栅格。另一个容易忽略的细节是 [Rt 初始化](src/ekf_quat_pose/src/ekf_node_vio_timesync_with_acc_pub.cpp#L1409) 先乘整个姿态块，再乘右下角，两个配置实际使用的航向对角项均为 `0.01 × 0.01 = 0.0001`。

## 6. 重定位是怎样完成的

带图定位分两条并行准备路径。`fastlio_mapping` [读取 origin.pcd、剔除非有限点并建树](src/FAST_LIO/src/laserMapping.cpp#L1125)，等收到 `/initial_odom_for_lio` 才订阅实时雷达和 IMU。`initial_align` 另读同一份 PCD 求初始位姿。静态地图发布器不参与两者之间的数据传递。

1. [准备目标云](src/FAST_LIO/src/initial_align.cpp#L553)。只取距**世界原点**三维距离小于 50 m 的有限点。裁剪球心不会随 `Init_Body_pos_*` 移动，若起点远离建图原点，正确区域可能已被裁掉。
2. [准备源云](src/FAST_LIO/src/initial_align.cpp#L244)。累计 10 帧，按 10 Hz 约 1 s。点先经 Livox 筛选，再按 `mapping/extrinsic_R/T` 变到 IMU 系。累计 50 条有效加速度，归一化平均方向后对齐 +Z。这里没有调用主定位的逐点去畸变或多帧运动补偿，适合静止初始化。初始 xyz 默认为零。
3. [粗对齐](src/FAST_LIO/src/initial_align.cpp#L609)。源云和目标云都做 0.2 m 体素滤波，先施加初始平移和重力对齐。[默认配置](src/FAST_LIO/config/initial_align.yaml) 关闭 Scan Context，航向和较大平移误差主要依赖初值及后续局部配准。
4. 可选 [Scan Context 搜索](src/FAST_LIO/src/initial_align.cpp#L365) 按两个水平轴各 [−5,5) m、步长 1 m 平移目标云，产生 100 个候选。用 [极坐标环与扇区内的最大高度](src/FAST_LIO/include/scancontext/Scancontext.cpp#L151) 描述场景，通过扇区循环移位估计航向，用余弦相似度评分，选择最小距离候选并取相反平移作用到源云。`detect_init_pose` 没有按相似度阈值拒绝最优候选。YAML 写了 40 环、120 扇区、20 m，但赋值给管理器的是未调用的 `scancontext_cal_yaw` 函数。实际粗配准路径使用 [类默认值](src/FAST_LIO/include/scancontext/Scancontext.h#L85) 20 环、60 扇区、80 m。
5. [精配准](src/FAST_LIO/src/initial_align.cpp#L638) 默认 `icp_mode=4`，使用多线程 FastGICP。其他模式依次为 1 PCL GICP、2 NDT、3 单线程 FastGICP、5 单线程 FastVGICP。默认方法通过 [局部邻域协方差](src/FAST_LIO/thirdparty/fast_gicp/include/fast_gicp/gicp/impl/fast_gicp_impl.hpp#L105) 加权源点到目标对应点的差异，优化刚体变换。默认用 20 邻点估计局部协方差，每次 `align` 内部默认上限 64 步。[外层](src/FAST_LIO/src/initial_align.cpp#L190) 最多调用 5 次，每次把增量左乘到累计位姿，目标早停条件为平移小于 1 cm、各旋转分量小于 1°。
6. [交接](src/FAST_LIO/src/initial_align.cpp#L689)。检查最终矩阵有限，归一化四元数，按 1 Hz 重发同一初始位姿 100 次。该里程计没有填写时间戳。[LIO 回调](src/FAST_LIO/src/laserMapping.cpp#L943) 只接收第一条，将其传给 IMU 初始化并禁用重复重力对齐。随后每帧回到第 4 节的点到面匹配。

**这是启动阶段的一次定位。** 当前节点没有运行中自动判定失锁、冻结错误地图、重新搜索并接管的完整流程。启动配准的外层早停比较没有对欧拉角取绝对值，绝对值较大的负角也可能通过。最终发布前未要求 `hasConverged()`、重叠率或匹配质量通过。矩阵数值有限，只能说明数值可用，不能证明对齐正确。

## 7. 离线验证结果

本机是 x86_64，`/opt/ros` 下只有 ROS 2 Jazzy，ROS1 catkin 顶层链接指向缺失的 Noetic 目录。随附 `devel` 程序为 AArch64，构建记录指向 `/home/nv/Localization_ws`。当前工作空间内没有 bag。因此本次验证独立编译了工作空间中的 ikd-Tree 和 FastGICP，使用本机 PCL 1.14，未启动 ROS 节点、飞控或真实传感器。以下测试只修改临时副本。

### 7.1 先验地图能否被读取

| 文件 | 头部 POINTS 与实际二进制点数 | 有限 XYZ | 原文件 PCL 读取 | 临时修正宽高后读取 | 原点 50 m 内 / 0.2 m 滤波后 |
|---|---:|---:|---|---|---:|
| `FAST_LIO/PCD/origin.pcd` | 88,815 | 88,815 | −1 | 成功 | 88,603 / 87,387 |
| `FAST_LIO/PCD/new.pcd` | 16,793 | 16,793 | −1 | 成功 | 16,789 / 16,656 |

两份 PCD 都是二进制，每点 8 个 float32，载荷长度等于 `POINTS × 32`。原始头部为 `WIDTH 0`、`HEIGHT 0`，本机报 `HEIGHT given (0) but no WIDTH!`。仅把副本改为 `WIDTH=点数`、`HEIGHT=1`，验证二进制载荷逐字节相同后即可读入。目标机的 PCL 版本需单独确认。

复刻 [退出保存逻辑](src/FAST_LIO/src/laserMapping.cpp#L1448) 也能复现。树展开后执行 `cloud.clear()` 并只赋值 `cloud.points`，得到 `size=88815, width=0, height=0`，写入后读回返回 −1。建议保存前同步 width、height，检查写入返回值并增加重新读取和点数一致性测试。`pcd_save_en=false` 控制逐帧积累保存，`save_new_map_to_pcd=true` 独立控制退出时写树。默认写 `new.pcd`，下次读 `origin.pcd`，两者不会自动切换。退出保存的是当时树中保留的有效点，移出窗口的点不一定还在。

### 7.2 ikd-Tree 校验

对修正头部后的每张图用 `pcl::PointXYZINormal` 建树，取第 `(j × 7919) mod N` 个点，j 从 0 到 99，添加 (0.02,0,−0.03) m 位移作为查询点。将树返回的 5 个平方距离逐项与遍历全图排序所得前 5 个比较，误差容限 10⁻⁵ m²。两图各 **100/100 通过**。另在旧图外的同一体素插入三轴分别为 100.01 m 和 100.10 m 的两个点，启用降采样后留下靠近体素中心的 100.10 m 点，盒删除后该区查询返回 0 点。该测试未覆盖高并发重建或长时间负载。

### 7.3 初始航向偏差实验

从修正头部的 `origin.pcd` 取原点 50 m 内点作目标。设真值平移为 (0.5, −0.3, 0.1) m，截取真值位置 12 m 内的地图点，用真值逆变换生成模拟源云。两云各做 0.2 m 体素滤波，已经水平，以单位位姿启动，关闭 Scan Context，复用仓库 FastGICP 和外层停止判断，OpenMP 线程数为 3。

| 初始航向偏差 | 源点数量 | 外层调用 | 最终平移误差 | 最终旋转误差 |
|---:|---:|---:|---:|---:|
| 5° | 19,365 | 2 | 约 0.0037 m | 约 0.041° |
| 90° | 18,001 | 5 | 约 3.27 m | 约 56.61° |

90° 组第 3 次调用曾返回内部收敛，此时旋转误差仍约 56.78°。这说明即便数据来自同一张地图，局部配准也可能收敛到错误位置。实验没有真实扫描遮挡、噪声、IMU、通信延迟等因素，不能据此推断实机精度、成功率或可靠航向范围。

## 8. 后续栅格建图的接口和限制

[rolling_map.yaml](src/incremental_map_publisher/config/rolling_map.yaml) 默认选择 `/cloud_registered` 和 `/Odometry`。[两个回调](src/incremental_map_publisher/include/rolling_map/rolling_map_node.hpp#L136) 独立执行，没有精确时间同步。里程计只用位置更新滚动窗口和通信原点。点云按世界 XYZ 直接写入，丢弃 intensity。首次里程计到达之前的点不入图。

| 层次 | 数据结构与尺度 | 用途 |
|---|---|---|
| 定位地图 | ikd-Tree，默认 0.2 m 降采样 | 为下一次扫描匹配找参考点 |
| [本地滚动块](src/incremental_map_publisher/include/rolling_map/rolling_grid_map_manager.hpp#L36) | 3×3×3 共 27 块，每块 30 m 见方，总边长 90 m。块内分辨率 0.04 m，每轴 751 个索引 | 记录首次占用，随里程计移入移出，复用重叠块，移出块落盘，返回时按记录加载 |
| [通信栅格](src/incremental_map_publisher/include/rolling_map/rolling_map_node.hpp#L172) | 相对最新里程计位置各轴约 ±40 m，硬编码 0.05 m | 将新增点编码为原点、编号和 uint32 键列表。`/rc_state.connected` 为真时按 10 Hz、150 kB/s 的配置预算分包发布 |

[GridMap](src/incremental_map_publisher/include/rolling_map/grid_map.hpp#L19) 对块内非负局部坐标按 `int((p + 0.5r)/r)` 取最近索引，以 `key = z·Nx·Ny + y·Nx + x` 线性化，存入 `unordered_map<uint32_t,bool>`。同一格仅首次写入返回 true。`/rolling_map_publisher/new_PC` 给出首次命中的原始世界点，未显式继承输入时间戳。`/rolling_map_publisher/communication/grid_PC_vec` 是重新量化后的通信结果。`limit_z_low/height` 检查在通信编码路径，不能依赖其过滤本地地图。

**接入建议**

- 保持 `world` 点坐标原样，避免再乘一次里程计。若另做射线更新，使用同帧 `/Odometry` 计算帧末雷达原点 `o_W = p_WI + R_WI t_IL`。帧末原点是近似值，精确逐点射线需要保留每点时间及轨迹。第二层 EKF 的最新值存在参考点、滤波延迟和时间差，不能直接替换同帧位姿。
- 当前滚动地图只记录命中，没有射线清空、未知与空闲区分、动态障碍衰减或障碍膨胀。未命中的格不能直接解释为空闲。若后续需要规划用占用地图，应保留原始帧观测与传感器原点，单独定义命中、穿过、未知、过期及重定位后的清图策略。仅消费 `new_PC` 会丢掉重复观测。
- 4 cm 是栅格间距，不能代表定位精度。10 m 处 1° 航向误差约对应 17.5 cm 的横向错位，超过 4 格。若速度为 4 m/s，10 ms 的时间偏差也对应 4 cm。比较两路点云时建议对同一段数据统计薄障碍留存、墙面厚度、重复占用、处理延迟和带宽。
- `world` 的原点或航向改变时，先保证历史格与新点属于同一坐标系，再决定迁移或重建。当前滚动节点没有接收定位重置通知。

## 9. 建议的维护顺序

| 优先级 | 证据与影响 | 建议验证或修改 |
|---|---|---|
| 先处理 | PCD 读回失败，见第 7 节。[滚动地图构建路径](src/incremental_map_publisher/CMakeLists.txt#L10) 写死 `/home/nv/.resource/`，且[启动时清理](src/incremental_map_publisher/include/rolling_map/rolling_map_node.hpp#L65) `map_files` 中符合规则的普通文件，目录缺失则退出。 | 使用独立运行目录和明确的保存策略，保护旧图。仓库自带 27 个块共 25,221 个键，但文件只存键数和键，`parameter.txt` 写 0.1 m，当前 YAML 写 0.04 m，解码前确认生成时尺度。 |
| 先处理 | [观测构造](src/FAST_LIO/src/laserMapping.cpp#L797) 对两份点云 `clear()` 后按下标写 `points`，即使容量仍在也已超出有效长度。`last_lidar_end_time_`、`acc_s_last` 首次去畸变前未见显式初始化。 | 按当前帧大小 resize 后再写，或使用 push_back。初始化前一帧时间和运动量，测试首帧、异常帧、空 IMU、边界点数。 |
| 先处理 | 无有效匹配时只使该次观测无效，主循环仍有发布与插图路径。[超时定时器](src/FAST_LIO/src/laserMapping.cpp#L1188) 和异常分支被注释。雷达时间回跳只清点云队列，未一起清时间队列。 | 同步重置缓存和组包状态。增加时间连续性、有效点比例、残差、可观测性及配准质量判定，失配时暂停写图。验收时覆盖断流、回放时间回跳、几何特征单一的长廊和错误初始航向。 |
| 接口一致性 | [里程计](src/FAST_LIO/src/laserMapping.cpp#L742) 在填充协方差之前发布，且位置与姿态块顺序需按状态定义复核，未写 twist。普通建图读取 `init_imu_pos_*` 后未见调用 `p_imu->set_init_pos`。 | 先按位置、旋转顺序填完再发，核验非零初始位置。不要把默认零 twist 作为实测静止依据。当前独立 EKF 使用固定观测噪声，所以不读取这里的协方差。 |
| 第二层 EKF | [缓存不足两条](src/ekf_quat_pose/src/ekf_node_vio_timesync_with_acc_pub.cpp#L703) 时，代码在写入本次观测前就调用更新并返回，使用的是旧值或初始值。超出缓存按端点处理，0.3 m 创新阈值只打印错误。重传播没有逐项回写修正历史。 | 测试启动、超迟、乱序、重叠延迟和跳变。先填当前观测，再按时间有效性选择更新或拒绝。检查辅助输出把 wxyz 向量直接赋给 Eigen 四元数的顺序，主输出已逐项赋值。 |
| 地图运行维护 | 离线发布器只在累积超过阈值时装包，最后不足阈值的点可能遗漏。没有可发包时仍按下标访问。断开通信时新增消息仍入队。 | 测试少量地图、空目录及断连，补尾包与空队列处理，限定缓存。检查分块文件附带分辨率、原点和版本信息。 |

建议用同一段 ROS1 录包同步记录 `/livox/lidar`、`/mavros/imu/data`、`/Odometry`、两路世界点云、`/LioDebug`、`/tf` 和所选 EKF 输出。先核对时间和参考点，再检查静止墙面、转弯重影、回到起点的漂移以及旧图初始配准。现有 [LioDebug](src/FAST_LIO/msg/LioDebug.msg) 已提供零偏、重力、迭代计数、降采样点数和分段耗时，建议再记录有效匹配点数、残差分布和更新是否真正成功。
