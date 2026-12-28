#include "refinement/mesh.hpp"
#include <iostream>

namespace forest {
/** @brief 使用不等长折线检查分段编辑对时间域、端点和插值条件的影响。 */
void checkMesh() {
    const nav::Box box{nav::Position::Constant(-10), nav::Position::Constant(10)};
    const auto problem = freeProblem({{0, 0, 0}, {1, 1, 1}, {3, 1, 0}, {4, 0, 0}}, box);
    const auto &state = problem.guide;
    const auto split = propose(problem, state, Edit::Split);
    const auto merged = propose(problem, state, Edit::Merge);
    const auto same = propose(problem, state, Edit::Preserve);
    constexpr double tolerance_s = 1e-12;
    const auto consistent = [&](const auto &candidate, int delta) {
        return candidate && candidate->isValid() && candidate->head == problem.head &&
            candidate->tail == problem.tail && candidate->guide.points_m.rows() == state.points_m.rows() + delta &&
            std::abs(candidate->guide.durations_s.sum() - state.durations_s.sum()) < tolerance_s;
    };
    if (!consistent(split, 1) || !consistent(merged, -1) || !consistent(same, 0)) {
        throw std::runtime_error("invalid mesh edit");
    }

    // 单段不能再合并，插入点须落在原曲线同一时刻，过短时禁止拆分。
    auto single = freeProblem({{0, 0, 0}, {1, 0, 0}}, box);
    const auto half = propose(single, single.guide, Edit::Split);
    const opt::Vector center(0.5, 0, 0);
    if (!half || !half->guide.points_m.transpose().isApprox(center) ||
        propose(single, single.guide, Edit::Merge)) {
        throw std::runtime_error("invalid single segment");
    }
    single.guide.durations_s.setConstant(2 * opt::SolveOptions{}.minimum_s);
    if (propose(single, single.guide, Edit::Split)) {
        throw std::runtime_error("minimum duration not respected");
    }
}
}

/** @brief 独立测试网格编辑。
 * @return 成功返回零，契约失败返回非零。
 */
int main() {
    try {
        forest::checkMesh();
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
