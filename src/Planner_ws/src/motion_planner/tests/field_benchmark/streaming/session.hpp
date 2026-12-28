#pragma once
#include "geometry/scene.hpp"
#include "core/solve.hpp"
#include "routing/atlas.hpp"

namespace forest {
namespace dc = DiffCorridor;
struct FrameStats {
    std::size_t added = 0;
    std::size_t removed = 0;
    std::size_t invalidated = 0;
    std::size_t clipped = 0;
    std::size_t blocked = 0;
    std::size_t pieces = 0;
    std::size_t reused = 0;
    std::size_t leaves = 0;
    std::size_t retained = 0;
    bool in_window = false;
    bool cold_ready = false;
    bool warm_ready = false;
    bool restarted = false;
    bool map_clear = false;
    bool cold_clear = false;
    bool reference_clear = false;
    bool migrated_clear = false;
    double capture_ms = 0;
    double cold_ms = 0;
    double update_ms = 0;
    double proof_ms = 0;
    double reuse_ms = 0;

    /** @brief 核对引用关系，禁止发布参考算法拒绝的曲线。
     * @return 计数自洽且不存在迁移误放时为真。
     */
    bool isValid() const {
        return retained <= leaves && reused <= pieces && (!migrated_clear || reference_clear)
            && (!warm_ready || in_window) && cold_ms >= 0 && update_ms >= 0;
    }
};

struct Snapshots {
    Field rebuilt;
    Field updated;
    FrameStats stats;

    /** @brief 核对同一任务帧的发布状态与计时记录。
     * @return 两个场的可用性与状态一致时为真。
     */
    bool isValid() const {
        return stats.isValid() && stats.cold_ready == bool(rebuilt) && stats.warm_ready == bool(updated);
    }
};

/** 单写者维护固定多种子覆盖。源折线与机体规格不允许随滚动接管改变。 */
class FieldSession {
    Seeds paths_m_;
    nav::Box domain_;
    RiskSet previous_;
    std::optional<dc::CorridorSession> session_;
    double resolution_m_ = 0;
    double body_m_ = 0;

    /** @brief 对全部固定种子重建会话，重建后的密集编号不能跨族使用。
     * @param obstacles 当前完整的体素实体索引。
     * @return 成功的原生场快照，无法发布则为空。
     */
    Field restart(const dc::ObstacleMap &obstacles);

    /** @brief 在固定域中应用非空闲集合差异，失败时丢弃不完整会话。
     * @param map 当帧地图，仅借用到本次调用结束。
     * @param query 米制机体包络及每帧独立的证据时刻。
     * @param risks 当帧全部风险格心（米）。
     * @param[in,out] stats 本轮障碍增减、阻塞与重启统计。
     * @return 更新并审计的场，不能安全发布时为空。
     */
    Field advance(const nav::MapView &map, const nav::Query &query, const RiskSet &risks,
                  FrameStats &stats);

public:
    /** @brief 捕获覆盖所有种子的初始固定域，逐分支加入同一会话。
     * @param map 初始帧世界地图。
     * @param query 该帧机体包络与证据。
     * @param paths_m 同一任务的有序米制世界折线。
     * @return 已审计初始场，重复初始化、空种子或生成失败返回空。
     */
    Field initialize(const nav::MapView &map, const nav::Query &query, const Seeds &paths_m);

    /** @brief 用同一风险集合分别重建和增量维护，全量交叉审计不计入增量时间。
     * @param map 新版世界地图。
     * @param query 当前证据与原机体规格。
     * @param cold_first 轮换对照顺序。
     * @return 两个独立快照，失效或失败的侧为空，域越窗则清空会话。
     */
    Snapshots refresh(const nav::MapView &map, const nav::Query &query, bool cold_first);
};

/** 单条折线的固定域会话。按帧串行更新，原轨迹和证明源快照终身不可变。 */
class Stream {
    struct Piece {
        std::vector<dc::Vec3> controls;
        dc::ProofResult source;
    };
    FieldSession fields_;
    Field original_;
    std::vector<Piece> pieces_;

    /** @brief 对原轨迹尝试证明迁移，任何缺叶均对原多项式整段补证。
     * @param field 当前新快照。
     * @param[in,out] stats 更新叶计数及段复用计数。
     * @return 所有段均可证明时为真。
     */
    bool migrate(const Field &field, FrameStats &stats) const;

    /** @brief 让完整证明和迁移路径对同一新场交叉检查。
     * @param field 通过独立审计的新场。
     * @param direct_first 轮换执行顺序，降低缓存偏差。
     * @param[in,out] stats 本帧验证时间及成功标志。
     */
    void compareProofs(const Field &field, bool direct_first, FrameStats &stats) const;

public:
    /** @brief 在初始帧冻结折线、生成域、原始场和已认证 NUBS 控制点。
     * @param map 首次世界系地图。
     * @param query 机体包络与使用时刻。
     * @param guide_m 已验证搜索折线。
     * @return 初始场、优化、几何与地图全部通过时为真，否则不进入迁移样本。
     */
    bool initialize(const nav::MapView &map, const nav::Query &query, const nav::Path &guide_m);

    /** @brief 更新会话并核验完全未改动的历史曲线，几何与原图均须单独放行。
     * @param map 当前帧地图。
     * @param query 相同尺寸的机体与当前时间证据。
     * @param cold_first 轮换重建与更新的先后次序。
     * @return 同一固定域的逐帧计时与安全结论，窗口丢失或更新失败不发布旧状态。
     */
    FrameStats step(const nav::MapView &map, const nav::Query &query, bool cold_first);
};
}
