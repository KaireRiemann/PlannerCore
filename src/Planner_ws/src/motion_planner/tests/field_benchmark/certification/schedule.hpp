#pragma once
#include "core/solve.hpp"

namespace forest {
/** 每次求解独占一个调度器，缓存与快照同寿命，禁止跨求解或地图复用。 */
class Schedule {
    struct Anchor {
        opt::Points controls_m;
        double radius_m = 0;
    };
    const Problem &problem_;
    const Field field_;
    Strategy strategy_;
    Trial &trial_;
    double margin_m_;
    opt::StabilityWindow gate_;
    opt::StabilityWindow window_;
    opt::Operators extraction_{degree, opt::Position, 0};
    std::vector<Anchor> anchors_;
    std::vector<opt::Candidate> pending_;

    /** @brief 仅在同一冻结场内对相位一致的控制多边形复用其已证扰动球。
     * @param piece 多项式段号。
     * @param polygon 世界系控制点（米）。
     * @return 获得整段双证书时为真，越界或未决均拒绝。
     */
    bool certifyPiece(std::size_t piece, const opt::Points &polygon);

    /** @brief 核对候选动力学、空间约束并更新最佳已证解。
     * @param curve 与候选完全同步的世界系样条。
     * @param candidate 含物理时长、内点和代价的接受步。
     * @return 所有连续硬验证通过时为真。
     */
    bool inspect(const Problem::Curve &curve, const opt::Candidate &candidate);

public:
    /** @brief 绑定单次求解的硬限、场快照与统计目标，串行使用。
     * @param problem 借用至本轮结束的硬问题。
     * @param field 共享的冻结场，绑定组传空。
     * @param strategy 本轮正交实验选项。
     * @param margin_m 软场罚项的激活距离（米）。
     * @param[in,out] trial 本轮的结果与验证计数，生命周期覆盖调度器。
     */
    Schedule(const Problem &problem, Field field, Strategy strategy, double margin_m, Trial &trial);

    /** @brief 仅对满足数值稳定条件的步强制即时检查，未证步不能参与可行快停。
     * @param step 当前已接受的无量纲解。
     * @param state 同步的世界系物理变量。
     * @param terms 代价分解及积分点违反量。
     * @param curve 当前尚未被下一次试探覆盖的曲线。
     * @return 连续稳定且获证时请求停止，否则继续。
     */
    std::optional<opt::Stop> accept(const opt::Solution &step, const opt::Variables &state,
                                   const opt::Breakdown &terms, const Problem::Curve &curve);

    /** @brief 退出时按成本顺序补证可能改善最佳结果的历史步，任何未决结果都不交付。 */
    void finish();
};
}
