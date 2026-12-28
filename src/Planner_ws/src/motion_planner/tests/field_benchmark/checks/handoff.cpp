#include "refinement/handoff.hpp"
#include <iostream>

namespace forest {
/** @brief 用非均匀三段轨迹验证内部接管、恰在节点和过短余段的处理。 */
void checkHandoff() {
    const nav::Box box{nav::Position::Constant(-10), nav::Position::Constant(10)};
    const auto problem = freeProblem({{0, 0, 0}, {1, 1, 1}, {3, 1, 0}, {4, 0, 0}}, box);
    const auto &state = problem.guide;
    const double first_s = state.durations_s(0);
    const double total_s = state.durations_s.sum();
    const double short_s = opt::SolveOptions{}.minimum_s / 2;
    const auto merged = cut(problem, state, first_s - short_s);
    const auto at_knot = cut(problem, state, first_s);
    constexpr double tolerance_s = 1e-12;
    if (cut(problem, state, total_s) || cut(problem, state, 0) ||
        !merged || !merged->merged_short_piece || !at_knot || at_knot->merged_short_piece ||
        at_knot->continuation.durations_s.size() != state.durations_s.size() - 1 ||
        std::abs(merged->continuation.durations_s.sum() - (total_s - first_s + short_s)) > tolerance_s) {
        throw std::runtime_error("invalid cut boundary");
    }

    // 余段未合并时，重生成的 NUBS 必须再现原曲线后半段的物理导数。
    const auto half = cut(problem, state, first_s / 2);
    if (!half || half->merged_short_piece || half->problem.tail != problem.tail) {
        throw std::runtime_error("invalid interior cut");
    }
    Problem::Curve original;
    Problem::Curve suffix;
    original.generate(state.points_m, problem.head, problem.tail, state.durations_s);
    suffix.generate(half->continuation.points_m, half->problem.head, half->problem.tail,
                    half->continuation.durations_s);
    constexpr double tolerance = 1e-7;
    const auto errors = seamError(half->problem, half->continuation);
    for (int rank = opt::Position; rank < opt::RankCount; ++rank) {
        const auto diff = (original.evaluate(0, 0.75, rank) - suffix.evaluate(0, 0.5, rank)).eval();
        if (half->problem.head.col(rank).isZero() || !(errors[rank] <= tolerance && diff.norm() <= tolerance)) {
            throw std::runtime_error("lost physical derivative at cut");
        }
    }
}
}

/** @brief 运行接管测试。
 * @return 全部边界和导数检查通过返回零，否则返回非零。
 */
int main() {
    try {
        forest::checkHandoff();
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
