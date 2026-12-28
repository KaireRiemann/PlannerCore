#pragma once
#include "refinement/mesh.hpp"

namespace forest {
struct Certified {
    Problem hard;
    Field field;
    Trial trial;
    double margin_m = 0;
    std::size_t seed = 0;

    /** @brief 检查本次规划交付所需的状态和地图余量。
     * @return 已有可行物理快照且原图余量非负时为真。
     */
    bool isValid() const {
        return hard.isValid() && trial.isValid() && std::isfinite(margin_m) && margin_m >= 0;
    }

    /** @brief 取本候选的共同时间与能量加权和。
     * @return 调用前已通过 isValid 的物理目标值，排除各自正则与罚项。
     */
    double cost() const {
        const auto &terms = trial.solution.best->terms;
        return terms.energy + terms.time;
    }
};

struct Progress {
    std::optional<Certified> best;
    int attempts = 0;
    int feasible = 0;
    int evaluations = 0;
    int improvements = 0;
    int margin_rejects = 0;

    /** @brief 核对累计求解量与历史最佳已证解。
     * @return 计数顺序有效且交付状态一致时为真。
     */
    bool isValid() const {
        return attempts >= feasible && feasible >= improvements && evaluations >= 0 &&
            (best ? best->isValid() && feasible > 0 : feasible == 0);
    }
};

struct Request {
    Mode mode = Mode::Field;
    int budget = 0;
    bool stable_exit = false;
    bool protect_margin = false;
    std::size_t seed = 0;

    /** @brief 仅支持原生解绑和 CIRI 绑定。
     * @return 求值上限合法，模式受支持。
     */
    bool isValid() const {
        return budget > 0 && (mode == Mode::Field || mode == Mode::Hull);
    }
};

/** @brief 在冻结帧上独立求解并经原始证书及地图复查后竞争历史交付解。
 * @param map 当前地图。
 * @param query 同一时刻的米制机体查询。
 * @param hard 本次七次问题，初始内点与段时长已就绪。
 * @param field 解绑场，绑定模式必须为空。
 * @param request 预算及选优策略。
 * @param initial_state 仅用于初始迭代的米制内点与秒制时长，空时使用问题引导。
 * @param[in,out] progress 单任务历史，未获证或不改善时保留旧解。
 */
void compete(const nav::MapView &map, const nav::Query &query, const Problem &hard,
             const Field &field, Request request, Progress &progress,
             const std::optional<opt::Variables> &initial_state = std::nullopt);

/** @brief 从上一个已证场解重新优化一个阶段，不复制旧证书。
 * @param map 当前地图。
 * @param query 同一时刻的米制机体查询。
 * @param edit 本次网格调整。
 * @param budget 函数评价上限。
 * @param protect_margin 真时拒绝原图附加半边长下界下降。
 * @param[in,out] progress 冻结任务的累计求解量和已证最优。
 */
void refine(const nav::MapView &map, const nav::Query &query, Edit edit, int budget,
            bool protect_margin, Progress &progress);
}
