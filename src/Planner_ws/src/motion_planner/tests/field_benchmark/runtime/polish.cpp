#include "runtime/polish.hpp"
#include "runtime/quality.hpp"
#include "certification/schedule.hpp"

namespace forest {
void compete(const nav::MapView &map, const nav::Query &query, const Problem &hard,
             const Field &field, Request request, Progress &progress,
             const std::optional<opt::Variables> &initial_state) {
    if (!request.isValid() || !hard.isValid() || (request.mode == Mode::Field) != bool(field)) {
        throw std::invalid_argument("invalid candidate request");
    }

    // 所有组共用时空能量逆、弱 Wolfe 和相同认证策略。失败试探同样计入预算。
    const opt::SolveOptions options;
    const opt::Coordinates coordinates(hard, options.minimum_s, options.scales);
    const Strategy strategy{ProofMode::Reuse, true, Metric::Coupled, false, request.stable_exit, request.budget};
    auto trial = solve(hard, coordinates, request.mode, field, strategy, initial_state);
    ++progress.attempts;
    progress.evaluations += trial.solution.evaluations;
    if (!trial.isValid()) {
        return;
    }

    // 绕开加速证书重放连续证明，并在相同地图二分机体附加半边长。
    const auto &best = *trial.solution.best;
    const auto &state = best.physical;
    Problem::Curve curve;
    curve.generate(state.points_m, hard.head, hard.tail, state.durations_s);
    Trial audit;
    Schedule verifier(hard, field, {}, 0, audit);
    verifier.accept({}, state, best.terms, curve);
    if (!audit.solution.best || (field && audit.field_passes != 1)) {
        throw std::runtime_error("reference certificate mismatch");
    }
    const auto extra_m = sweptMargin(map, query, curve);
    if (!extra_m) {
        return;
    }

    // 软目标只在单次求解内部排序。跨网格和跨通道只比较物理目标。
    ++progress.feasible;
    Certified candidate{hard, field, std::move(trial), *extra_m, request.seed};
    if (progress.best && candidate.cost() >= progress.best->cost()) {
        return;
    }
    if (progress.best && request.protect_margin && candidate.margin_m < progress.best->margin_m) {
        ++progress.margin_rejects;
        return;
    }
    progress.best = std::move(candidate);
    ++progress.improvements;
}

void refine(const nav::MapView &map, const nav::Query &query, Edit edit, int budget,
            bool protect_margin, Progress &progress) {
    if (!progress.best) {
        return;
    }
    const auto &previous = *progress.best;
    if (!previous.field) {
        throw std::invalid_argument("unbound field required");
    }

    // 仅重置引导、正则参考和求解历史，保留旧交付解供无条件回退。
    const auto next = propose(previous.hard, previous.trial.solution.best->physical, edit);
    if (!next) {
        return;
    }
    const auto field = previous.field;
    compete(map, query, *next, field, {Mode::Field, budget, false, protect_margin, previous.seed}, progress);
}
}
