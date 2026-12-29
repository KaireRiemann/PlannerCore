#include "simulation/forest_preview.hpp"
#include "config/offline.hpp"
#include "optimization/parameterization/guide.hpp"
#include "optimization/solver/preconditioner.hpp"
#include "verification/offline_preview.hpp"

namespace motion_planner::simulation {
namespace {

constexpr int degree = mapping::planning::septic_degree;
using Problem = optimization::Problem<degree>;
using Verdict = mapping::planning::Verdict;
using Box = mapping::planning::Box;

/** @brief 从世界系折线生成定长上限的边，逐边委托建图侧验证整盒。
 * @param context 当前地图、起点和目标，调用期间只读。
 * @param options 分段和显示配置。
 * @param via 可选单个绕行点，世界系米。
 * @return 已通过走廊检查的引导和盒，越窗、退化或证据不足时为空。
 */
std::optional<PreviewPath> corridor(const PlanningContext &context, const ForestOptions &options,
                                    const std::optional<Position> &via) {
    const auto &view = *context.sample->view;
    const auto &limits = context.options;
    const mapping::planning::Query query{view.stampNs() + limits.map_timeout_ns,
                                         limits.evidence_age_ns, limits.half_extent_m};
    PreviewPath path;
    path.guide_m.push_back(context.sample->position_m);
    const auto extend = [&](const Position &target) {
        const Position start = path.guide_m.back();
        const Position delta = target - start;
        const double count = std::ceil(delta.norm() / options.segment_m);
        constexpr int maximum_edges = 128;
        if (!(count >= 1 && count <= maximum_edges)) {
            return false;
        }
        for (int step = 1; step <= static_cast<int>(count); ++step) {
            path.guide_m.push_back(start + (step / count) * delta);
        }
        return true;
    };
    if ((via && !extend(*via)) || !extend(context.goal_m)) {
        return std::nullopt;
    }

    // 只消费通过硬证据检查的完整走廊，不能用空闲格心代替机体包络。
    auto boxes = view.corridor(path.guide_m, limits.padding_m, query);
    if (!boxes) {
        return std::nullopt;
    }
    path.boxes = std::move(*boxes);
    return path;
}

/** @brief 沿水平方向搜索有限个折线绕行候选，直达走廊优先。
 * @param context 冻结的世界系地图请求。
 * @param options 横向枚举上限与分段长度。
 * @return 已证实的直线走廊或首个可用折线，失败不推断全局无路。
 */
std::optional<PreviewPath> findGuide(const PlanningContext &context, const ForestOptions &options) {
    const auto &view = *context.sample->view;
    if (!view.locate(context.goal_m)) {
        return std::nullopt;
    }
    auto direct = corridor(context, options, std::nullopt);
    if (direct) {
        return direct;
    }
    const auto &start = context.sample->position_m;
    const Position middle = (start + context.goal_m) / 2.0;
    const Position lateral = Position::UnitZ().cross(context.goal_m - start).normalized();
    if (!lateral.allFinite() || lateral.isZero()) {
        return std::nullopt;
    }
    for (int offset = 1; offset <= options.detour_steps; ++offset) {
        for (double sign : {-1.0, 1.0}) {
            const Position via = middle + sign * offset * view.resolutionM() * lateral;
            auto path = corridor(context, options, via);
            if (path) {
                return path;
            }
        }
    }
    return std::nullopt;
}

/** @brief 把建图侧的参考点闭盒转换成六个外法向半空间，避免二次膨胀。
 * @param box 通过 MapView 验证的世界系米制盒。
 * @return 可供 Bézier 凸包评价的单段约束。
 */
optimization::Corridor planes(const Box &box) {
    optimization::Corridor result;
    for (int axis = 0; axis < Position::RowsAtCompileTime; ++axis) {
        result.push_back({Position::Unit(axis), -box.upper_m(axis)});
        result.push_back({-Position::Unit(axis), box.lower_m(axis)});
    }
    return result;
}

/** @brief 生成静止到静止的虚拟请求，路径时间由速度包络估算。
 * @param path 有序折线与同拓扑走廊，米。
 * @param options 已校验的物理限制。
 * @param solve 时间映射下界与巡航比例。
 * @return 连续状态和时间种子，退化边或无法分配时长时为空。
 */
std::optional<Problem> bindGuide(const PreviewPath &path, const ForestOptions &options,
                            const optimization::ExperimentOptions &solve) {
    Problem problem;
    problem.head.col(optimization::Position) = path.guide_m.front();
    problem.tail.col(optimization::Position) = path.guide_m.back();
    problem.policy = options.policy;
    for (const auto &box : path.boxes) {
        problem.corridors.push_back(planes(box));
    }

    // 只为静态预览构造独立静止边界，绝不把缺失的里程计 twist 解释为实测速度。
    optimization::GuidePath guide;
    guide.samples_m.resize(path.guide_m.size(), Position::RowsAtCompileTime);
    for (optimization::Index row = 0; row < guide.samples_m.rows(); ++row) {
        guide.samples_m.row(row) = path.guide_m[row].transpose();
        guide.knots.push_back(row);
    }
    auto seed = optimization::makeGuide(optimization::reserveForReplay(problem), guide,
                                        solve.minimum_s, solve.cruise_fraction);
    if (!seed) {
        return std::nullopt;
    }
    problem.guide = std::move(*seed);
    return problem;
}

/** @brief 对已通过连续复核的候选采样，保留与实际多项式一致的相对时间。
 * @param problem 当前请求及固定物理端点。
 * @param solution 已经通过运动学和地图检查的独立解。
 * @param samples 每段等分区间数，正整数。
 * @param[in,out] path 保留引导与走廊，填入世界系轨迹点、秒数及工作量。
 */
void sample(const Problem &problem, const optimization::VerifiedResult &solution, int samples,
            PreviewPath &path) {
    const auto &values = solution.best->physical;
    Problem::Curve curve;
    curve.generate(values.points_m, problem.head, problem.tail, values.durations_s);
    double elapsed_s = 0.0;
    for (optimization::Index piece = 0; piece < values.durations_s.size(); ++piece) {
        for (int step = 0; step < samples; ++step) {
            const double fraction = static_cast<double>(step) / samples;
            path.samples_m.push_back(curve.evaluate(piece, fraction));
            path.elapsed_s.push_back(elapsed_s + fraction * values.durations_s(piece));
        }
        elapsed_s += values.durations_s(piece);
    }
    path.samples_m.push_back(problem.tail.col(optimization::Position));
    path.elapsed_s.push_back(elapsed_s);
    path.iterations = solution.iterations;
    path.evaluations = solution.evaluations;
    path.factorizations = solution.metric.builds;
}

/** @brief 联合求解并以轨迹末时刻的证据寿命复核，版本提交由监督器处理。
 * @param context 本次静态预览冻结快照。
 * @param options 仿真几何参数和预条件策略。
 * @return 仅 Clear 携带采样轨迹，已知碰撞与缺少证据分开返回。
 */
PreviewDecision compute(const PlanningContext &context, const ForestOptions &options) {
    if (!context.isValid()) {
        return {};
    }
    auto path = findGuide(context, options);
    const auto &view = *context.sample->view;
    const auto &limits = context.options;
    const auto switch_ns = view.stampNs() + limits.map_timeout_ns;
    if (!path) {
        const mapping::planning::Query query{switch_ns, limits.evidence_age_ns, limits.half_extent_m};
        const auto verdict = view.checkSegment(context.sample->position_m, context.goal_m, query);
        return {verdict == Verdict::Blocked ? Verdict::Blocked : Verdict::Indeterminate, nullptr};
    }

    // 复用离线求解器和相同的软余量，硬检查仍保留原始盒与运动学限值。
    optimization::ExperimentOptions solve;
    solve.metric = options.metric;
    auto problem = bindGuide(*path, options, solve);
    if (!problem) {
        return {};
    }
    const auto soft = optimization::reserveForReplay(*problem);
    const auto result = optimization::ExperimentSolver<degree>(soft, *problem, solve).solve();
    if (!result.isValid()) {
        return {};
    }

    // 预览只在同一快照有效。以最晚展示时刻切换，证据还须覆盖整个候选时域。
    const verification::Window window{switch_ns, switch_ns, options.split_budget, solve.verification_depth};
    const optimization::Continuation<degree> candidate{problem->head, problem->tail, result.best->physical};
    const auto check = verification::review(context, context, window, view.stampNs(), *problem, candidate,
                                            verification::Purpose::Main);
    if (check != verification::Preview::Clear) {
        return {check == verification::Preview::Blocked ? Verdict::Blocked : Verdict::Indeterminate, nullptr};
    }
    sample(*problem, result, options.samples_per_piece, *path);
    return {Verdict::Clear, std::make_shared<const PreviewPath>(std::move(*path))};
}

}  // namespace

PreviewTask forestPreview(const ForestOptions &options) {
    if (!options.isValid()) {
        throw std::invalid_argument("invalid forest preview settings");
    }
    return [options](const PlanningContext &context) { return compute(context, options); };
}

}  // namespace motion_planner::simulation
