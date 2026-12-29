#pragma once

#include <Eigen/Core>
#include <array>
#include <cstdint>
#include <optional>
#include <memory>
#include <vector>
#include <unordered_map>

namespace mapping {
class Mapper;

namespace planning {

using Position = Eigen::Vector3d;
using GridIndex = Eigen::Vector3i;
constexpr std::size_t quintic_degree = 5;
using BezierPiece = std::array<Position, quintic_degree + 1>;

constexpr std::size_t septic_degree = 7;
using SepticPiece = std::array<Position, septic_degree + 1>;

enum class Cell { Outside, Unknown, Occupied, RecentHit, Unverified, Expired, Free };
enum class StaticHold { Disabled, SensorNeighborhood };
enum class Verdict { Clear, Blocked, Indeterminate };

/** 世界系轴对齐闭盒，单位 m。走廊盒描述机体参考点的可选位置。 */
struct Box {
    Position lower_m = Position::Zero();
    Position upper_m = Position::Zero();

    /** @brief 检查闭盒，允许退化为点或面。
     * @return 两端有限且各轴有序时为真。
     */
    bool isValid() const;
};

/** 查询的最晚使用时刻与实测证据寿命。半边长含机体及误差，采用世界系外包立方体。 */
struct Query {
    std::uint64_t until_ns = 0;
    std::uint64_t evidence_age_ns = 0;
    double half_extent_m = 0;

    /** @brief 检查 ROS 绝对时间、时效预算及非负包络。
     * @return 时间与预算为正且包络有效时为真。
     */
    bool isValid() const;
};

/** 世界系半空间，内部满足 normal·p <= limit_m，法向为单位向量。 */
struct Facet {
    Position normal = Position::Zero();
    double limit_m = 0.0;
};

/** 闭盒与附加斜切半空间的交集，约束机体参考点。 */
struct Polytope {
    Box bounds;
    std::vector<Facet> cuts;

    /** @brief 检查点是否同时满足外盒和全部分离平面。
     * @param point_m 世界系米。
     * @return 非有限输入或任一越界返回假。
     */
    bool contains(const Position &point_m) const;
};

/** 单次融合后的不可变局部地图。所有查询可并发执行，无 ROS 或存储访问。 */
class MapView {
public:
    /** @brief 在写线程冻结粗细分类和连续在窗期间的最近有效观测。
     * @param source 已成功融合带时间戳扫描的地图，仅构造时借用，期间禁止写入。
     * @param previous_static 仅静态、单层场景可选的同一 Mapper 上一帧，非所有权借用至构造结束。
     * 仅连续在窗且仍严格空闲的体素可保留原始观测时刻，不延长证据寿命。
     * @param hold 仅静态单层仿真可在连续近场内暂停既有空闲证据老化，默认关闭。
     * @param retain_static_hits 静态无噪声场景下连续在窗的实测命中保持阻断，默认关闭。
     * @throws std::invalid_argument 未启用观测、无有效采样时间或窗口不可用。
     */
    explicit MapView(const Mapper &source, const MapView *previous_static = nullptr,
                     StaticHold hold = StaticHold::Disabled, bool retain_static_hits = false);

    /** @brief 判断相邻不可变快照间，区域内原先可通行的证据是否只增不减。
     * @param prior 同一来源的前一帧，只在调用期间借用。
     * @param region 世界系参考点包围盒（米），内部再按查询包络扩张。
     * @param query 原证明使用的固定时域与机体尺寸，禁止延长时间或放大包络。
     * @return 可继承相同查询的既有正证明时为真，断帧、出窗和风险块必须完整复核。
     */
    bool preserves(const MapView &prior, const Box &region, const Query &query) const;

    /** @brief 查询相邻版本中新增可通行分类是否可能影响局部搜索。
     * @param prior 原始快照，调用期间只读借用。
     * @param area 世界系关注区域（米），应已包含机体。
     * @return 新增空闲、换窗或无法取得连续差分时为真，只用于触发探索。
     */
    bool mayOpen(const MapView &prior, const Box &area) const;

    /** @brief 获取当前 Mapper 生命周期内的扫描序号。
     * @return 观测帧递增序号，重建地图后重新计数。
     */
    std::uint64_t revision() const { return revision_; }

    /** @brief 获取冻结扫描的采样时刻。
     * @return ROS 时钟纳秒，非构造时刻。
     */
    std::uint64_t stampNs() const { return stamp_ns_; }

    /** @brief 获取粗格边长。
     * @return 世界系米。
     */
    double resolutionM() const { return resolution_m_; }

    /** @brief 获取半开窗口的世界坐标边界。
     * @return 最小端包含、最大端排除，单位 m。
     */
    Box bounds() const;

    /** @brief 将世界位置量化到粗格，负坐标使用向下取整。
     * @param position_m 世界坐标（m）。
     * @return 世界格号，越窗或非有限时为空。
     */
    std::optional<GridIndex> locate(const Position &position_m) const;

    /** @brief 计算当前窗口内粗格的格心。
     * @param index 世界格号。
     * @return 世界系格心（m），窗外为空。
     */
    std::optional<Position> center(const GridIndex &index) const;

    /** @brief 查询粗细层合并后的单格证据，不做机体膨胀。
     * @param index 世界粗格号。
     * @param query 使用时刻与时效要求，包络仅在几何接口使用。
     * @return 仅新鲜、实测且无命中冲突的空闲格返回 Free，非法条件返回 Unverified。
     */
    Cell inspect(const GridIndex &index, const Query &query) const;

    /** @brief 检查沿闭线段移动的立方体，退化线段用于单点查询。
     * @param start_m 世界起点（m）。
     * @param end_m 世界终点（m）。
     * @param query 空间与时效约束，接触也视为相交。
     * @return 全部覆盖时 Clear，确认相交时 Blocked，越界、证据不足或输入错误时 Indeterminate。
     */
    Verdict checkSegment(const Position &start_m, const Position &end_m,
                         const Query &query) const;

    /** @brief 验证参考点闭盒内所有位置的静态净空。
     * @param region 世界系闭盒（m），尚未计入机体尺寸。
     * @param query 空间与时效约束。
     * @return 整盒已知空闲时 Clear，接触风险格时 Blocked，其余情况 Indeterminate。
     */
    Verdict checkRegion(const Box &region, const Query &query) const;

    /** @brief 验证单段五次 Bernstein 静态扫掠体，按参数中点二分。
     * @param controls_m 归一化参数从零到一的六个世界系控制点（m）。
     * @param query 最晚使用时间覆盖整个曲线区间，不包含动态障碍预测。
     * @param split_budget 整次查询允许的最大二分次数，耗尽后不猜测未证区间。
     * @return 所有子段通过时 Clear，曲线上有碰撞见证时 Blocked，其他情况 Indeterminate。
     */
    Verdict checkMotion(const BezierPiece &controls_m, const Query &query,
                        std::size_t split_budget) const;

    /** @brief 验证七次 Bernstein 静态扫掠体，使用与五次相同的全局二分预算。
     * @param controls_m 世界系控制点（米），按归一化相位升序排列，仅调用时借用。
     * @param query 覆盖整段的最晚使用时间及机体包络。
     * @param split_budget 所有子段共享的二分次数上限。
     * @return 严格覆盖返回 Clear，碰撞见证返回 Blocked，证据或预算不足返回 Indeterminate。
     */
    Verdict checkMotion(const SepticPiece &controls_m, const Query &query,
                        std::size_t split_budget) const;

    /** @brief 验证折线各边的轴对齐外包盒，按给定余量对参考点空间扩张。
     * @param guide_m 至少两个有序世界系引导点（m）。
     * @param padding_m 各轴两侧额外扩展的距离（m），应为正。
     * @param query 一致的机体与时效约束。
     * @return 每条边一个有公共端点邻域的安全盒。任一盒不通过或输入无效则整体为空。
     */
    std::optional<std::vector<Box>> corridor(const std::vector<Position> &guide_m,
                                             double padding_m, const Query &query) const;

    /** @brief 验证种子边外包盒并在已知空闲区按六个面分别扩张。
     * @param start_m 世界系线段起点（米）。
     * @param end_m 世界系线段终点（米）。
     * @param expansion_m 每个面的扩张上限（米），不足时保留非对称余量。
     * @param query 指定机体包络和最晚使用时刻的只读查询。
     * @return 包含种子边的参考点闭盒，种子本身未证实或上限非法时为空。
     */
    std::optional<Box> inflateSeed(const Position &start_m, const Position &end_m,
                                   double expansion_m, const Query &query) const;

    /** @brief 在已观测自由空间中生成包含种子边的凸多面体。
     * @param start_m 世界系种子起点（米）。
     * @param end_m 世界系种子终点（米）。
     * @param padding_m 各方向最大扩张（米），须为正。
     * @param query 机体外包及最晚使用时刻。
     * @param iterations CIRI 分离轮数，至少一次。
     * @return 每个非自由格均被严格分离才有值，越窗处裁剪，接触则失败。
     */
    std::optional<Polytope> inflatePolytope(const Position &start_m, const Position &end_m,
                                           double padding_m, const Query &query,
                                           int iterations = 2) const;

    /** @brief 逐格重验历史凸域，不能仅验证中心线。
     * @param region 世界系参考点凸域（米）。
     * @param query 当前地图版本的包络与时效。
     * @param iterations CIRI 分离轮数，至少一次。
     * @return 每个非自由格均有分离面才为真，未知、接触和非法输入均拒绝。
     */
    bool certifies(const Polytope &region, const Query &query) const;

private:
    struct Evidence {
        Cell state = Cell::Unknown;
        std::optional<std::uint64_t> clear_ns;
    };

    /** @brief 合并一个父格的概率分类与观测有效期。
     * @param source 构造期间独占的同版本地图。
     * @param grid 世界粗格号，必须在窗内。
     * @return 独立证据副本，命中优先于空闲。
     */
    Evidence capture(const Mapper &source, const GridIndex &grid) const;

    /** @brief 将已确认在窗内的世界格映射到快照线性存储。
     * @param index 不带环槽编号的世界格号。
     * @return 当前快照的连续偏移。
     */
    std::size_t offset(const GridIndex &index) const;

    /** @brief 判断世界格号是否在本版本的半开窗口中。
     * @param index 世界格号。
     * @return 在窗内为真。
     */
    bool contains(const GridIndex &index) const;

    /** @brief 遍历膨胀后的候选格，线段模式额外剔除未触及的格。
     * @param region 参考点的世界系包围盒（m）。
     * @param query 机体包络与证据要求。
     * @param segment 有值时为待检查的线段两端，否则检查整个盒。
     * @return 确认风险优先于未知，仅完整通过时返回 Clear。
     */
    Verdict scan(const Box &region, const Query &query,
                 const std::optional<std::array<Position, 2>> &segment) const;

    /** @brief 记录严格空闲格连续进入静态雷达近场的时间，不改动原始实测时戳。
     * @param origin_m 当前激光原点，世界系米。
     * @param blind_m 非负盲区半径（米），外加一格覆盖斜穿体素。
     * @param previous 同一地图的相邻快照，只在本次构造中借用，首帧或断帧为空。
     */
    void holdNearField(const Position &origin_m, double blind_m, const MapView *previous);

    // 身份令牌不引用父快照。断帧、分辨率变化及细图模式不产生可继承差分。
    struct Identity {};
    std::shared_ptr<const Identity> identity_ = std::make_shared<Identity>();
    std::shared_ptr<const Identity> parent_;
    static constexpr int tile_width = 4;
    static constexpr std::uint8_t restricted = 1;
    static constexpr std::uint8_t opened = 2;
    GridIndex tile_count_ = GridIndex::Zero();
    std::vector<std::uint8_t> changes_;

    /** @brief 计算当前窗口内相对块号的稠密偏移。
     * @param tile 三轴非负且严格小于块计数。
     * @return 当前快照变化表下标，不能跨版本复用。
     */
    std::size_t tileOffset(const GridIndex &tile) const;

    /** @brief 检查闭盒覆盖块，边界额外保留一格以包含相切体素。
     * @param prior 上版不可变地图。
     * @param area 世界系已扩张包围盒（米）。
     * @param mask 关注的证据变化位。
     * @return 有变化或无法证明覆盖时为真。
     */
    bool touched(const MapView &prior, const Box &area, std::uint8_t mask) const;

    std::unordered_map<std::size_t, std::uint64_t> near_since_ns_;
    GridIndex lower_ = GridIndex::Zero();
    GridIndex upper_ = GridIndex::Zero();
    double resolution_m_ = 0;
    std::uint64_t stamp_ns_ = 0;
    std::uint64_t revision_ = 0;
    std::vector<Evidence> cells_;
};

} // namespace planning
} // namespace mapping
