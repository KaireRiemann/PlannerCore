#include "certification/schedule.hpp"
#include <DiffCorridor.hpp>

namespace forest {
namespace dc = DiffCorridor;
namespace {
using Milliseconds = std::chrono::duration<double, std::milli>;
// 比原硬检查的 1 nm 数值保护带再宽一个数量级，临界点交回原库。
constexpr double guard_m = 1e-8;

/** @brief 用单步稳定性预测何时必须立刻验证，真实连续计数仍由独立窗口维护。
 * @return 除连续次数外与默认规则一致的副本。
 */
opt::Stability immediate() {
    opt::Stability config;
    config.consecutive = 1;
    return config;
}

/** @brief 同一见证的凸恢复场在控制点上的最大上界同时约束整段场值和硬覆盖。
 * @param field 已审计场，阈值证书须携带单元见证。
 * @param controls 单段米制控制点，至少一个。
 * @return 含舍入余量的场上界（米），见证不统一或深度不足时为空。
 */
std::optional<double> convexBound(const dc::Corridor &field, const std::vector<dc::Vec3> &controls) {
    dc::QueryHint hint;
    std::optional<dc::CellId> witness;
    double upper_m = -std::numeric_limits<double>::infinity();
    for (const auto &point : controls) {
        const auto result = field.queryAbove(point, -guard_m, hint);
        if (!result.hasUpperBoundCertificate() || !result.witness ||
            (witness && result.witness != witness) || !std::isfinite(result.upper_bound_m)) {
            return std::nullopt;
        }
        witness = result.witness;
        upper_m = std::max(upper_m, result.upper_bound_m);
    }
    return upper_m;
}

/** @brief 只把全叶均来自固定单元凸恢复界的证明转成可移动证书。
 * @param proof 由当前快照刚刚生成的完整成功证明。
 * @return 最松叶上界（米），相切界或球界缺少可迁移的硬面裕度时为空。
 */
std::optional<double> transferable(const dc::ProofResult &proof) {
    double upper_m = -std::numeric_limits<double>::infinity();
    for (const auto &leaf : proof.pieces) {
        if (!leaf.witness_cell || leaf.bound_method != dc::BoundMethod::CellRecovery ||
            !leaf.field_certified || !std::isfinite(leaf.max_field_upper_bound_m)) {
            return std::nullopt;
        }
        upper_m = std::max(upper_m, leaf.max_field_upper_bound_m);
    }
    if (proof.pieces.empty() || upper_m >= -guard_m) {
        return std::nullopt;
    }
    return upper_m;
}
}

Schedule::Schedule(const Problem &problem, Field field, Strategy strategy, double margin_m, Trial &trial)
    : problem_(problem), field_(std::move(field)), strategy_(strategy), trial_(trial),
      margin_m_(margin_m), gate_(immediate()), window_(opt::Stability{}),
      anchors_(problem.corridors.size()) {}

bool Schedule::certifyPiece(std::size_t piece, const opt::Points &polygon) {
    auto &stats = trial_.proof;
    auto &anchor = anchors_.at(piece);
    if (!polygon.allFinite()) {
        return false;
    }
    // Bernstein 基非负且和为一。逐点位移上界也覆盖每个子区间，不逐步移动锚点。
    if (strategy_.proof == ProofMode::Reuse && anchor.radius_m > 0 &&
        (polygon - anchor.controls_m).rowwise().norm().maxCoeff() < anchor.radius_m) {
        ++stats.reused;
        return true;
    }

    // 快速层仅承认所有控制点共享同一凸见证，否则退到库内的相切上界和自适应细分。
    std::vector<dc::Vec3> controls;
    controls.reserve(polygon.rows());
    for (const auto &row : polygon.rowwise()) {
        controls.emplace_back(row.transpose());
    }
    std::optional<double> upper_m;
    if (strategy_.proof != ProofMode::Reference) {
        upper_m = convexBound(*field_, controls);
    }
    if (upper_m) {
        ++stats.convex;
    } else {
        dc::ProofOptions options;
        options.max_subdivision_depth = opt::SolveOptions{}.verification_depth;
        ++stats.recursive;
        const auto proof = dc::certifyBezier(*field_, controls, options);
        if (!proof || !proof.field_certified || !proof.polytope_certified) {
            stats.violations += static_cast<int>(proof.observed_violation);
            stats.unresolved += static_cast<int>(!proof.observed_violation);
            return false;
        }
        stats.leaves += static_cast<int>(proof.pieces.size());
        if (strategy_.proof == ProofMode::Reuse) {
            upper_m = transferable(proof);
        }
    }

    // 恢复场梯度是面法向的凸组合。以库中法向长度上限 2 放大位移，保留严格余量。
    if (strategy_.proof == ProofMode::Reuse && upper_m) {
        constexpr double normal_limit = 2;
        anchor = {polygon, (-*upper_m - guard_m) / normal_limit};
    }
    return true;
}

bool Schedule::inspect(const Problem::Curve &curve, const opt::Candidate &candidate) {
    auto &record = trial_.solution;
    ++record.checks;
    const auto &blocks = curve.normalizedCoefficients();
    const int depth = opt::SolveOptions{}.verification_depth;
    if (opt::verify(problem_, blocks, candidate.physical.durations_s, depth) != opt::Check::Clear) {
        return false;
    }

    // 场内采样只能提供失败见证。放行仍要求每段都有有效的连续证书。
    if (field_) {
        ++trial_.field_checks;
        for (std::size_t piece = 0; piece < blocks.size(); ++piece) {
            if (!certifyPiece(piece, extraction_.tree.front() * blocks[piece])) {
                return false;
            }
        }
        ++trial_.field_passes;
    }

    // 成本相同保留更早的接受步，避免延迟检查改变并列时的选择。
    const auto &best = record.best;
    if (!best || candidate.terms.total() < best->terms.total() ||
        (candidate.terms.total() == best->terms.total() && candidate.iteration < best->iteration)) {
        record.best = candidate;
    }
    return true;
}

std::optional<opt::Stop> Schedule::accept(const opt::Solution &step, const opt::Variables &state,
                                          const opt::Breakdown &terms, const Problem::Curve &curve) {
    const auto begin = nav::Clock::now();
    const bool needed = !strategy_.delay || gate_.append(step, state, terms, problem_.policy, true);
    bool clear = false;
    if (field_ && strategy_.proof != ProofMode::Reference &&
        terms.peak_excess[opt::Position] > margin_m_ + guard_m) {
        ++trial_.proof.sampled_rejections;
    } else if (needed) {
        clear = inspect(curve, {state, terms, step.iterations, step.iterations == 0});
    } else {
        pending_.push_back({state, terms, step.iterations, step.iterations == 0});
        ++trial_.proof.deferred;
    }
    trial_.verify_ms += Milliseconds(nav::Clock::now() - begin).count();
    if (window_.append(step, state, terms, problem_.policy, clear)) {
        return opt::Stop::Stable;
    }
    return std::nullopt;
}

void Schedule::finish() {
    if (pending_.empty()) {
        return;
    }
    const auto begin = nav::Clock::now();
    std::stable_sort(pending_.begin(), pending_.end(), [](const auto &left, const auto &right) {
        return left.terms.total() < right.terms.total();
    });

    // 只重建尚有机会赢过已证候选的曲线。拒绝点不能借用目标工作区中最后一次试探的系数。
    Problem::Curve curve;
    for (const auto &candidate : pending_) {
        const auto &best = trial_.solution.best;
        if (best && candidate.terms.total() > best->terms.total()) {
            break;
        }
        ++trial_.proof.replayed;
        const auto &state = candidate.physical;
        curve.generate(state.points_m, problem_.head, problem_.tail, state.durations_s);
        if (inspect(curve, candidate)) {
            break;
        }
    }
    trial_.verify_ms += Milliseconds(nav::Clock::now() - begin).count();
}
}
