#include "cases.hpp"
#include "optimization/cost/arc_length.hpp"
#include "conditioning.hpp"
#include "continuation.hpp"
#include "verified.hpp"
#include "guide.hpp"
#include "metric.hpp"
#include "coupled.hpp"
#include <iostream>
#include <iomanip>

namespace motion_planner::optimization::comparison {

/** @brief 显式失败以保证 Release 下断言仍有效。
 * @param condition 预期条件。
 * @param reason 不满足时抛出的错误描述。
 */
void require(bool condition, const std::string &reason) {
    if (!condition) {
        throw std::runtime_error(reason);
    }
}

/** @brief 构造显含绝对时间和各阶状态的非线性回调。
 * @param point 世界系样本，时间相对切换点。
 * @return 未乘求积权重的值和全部偏导。
 */
Differential tracking(const Sample &point) {
    Differential result;
    constexpr double rate = 0.13;
    const double gain = 1.0 + rate * point.elapsed_s;
    for (int rank = Position; rank < RankCount; ++rank) {
        const double quadratic = 0.5 * point.state[rank].squaredNorm();
        result.cost += gain * quadratic;
        result.explicit_time += rate * quadratic;
        result.state[rank] = gain * point.state[rank];
    }
    return result;
}

/** @brief 检验全部无量纲坐标、物理时钟、事件和复合目标。
 * @param mode 稠密、固定叶集或分层模式。
 * @param vary 是否对两端状态、时长耦合及直接边界代价共同差分。
 * @param pieces 测试段数。
 */
void differentiate(Mode mode, Index pieces, bool vary = false) {
    auto problem = zigzag(pieces, 0.47);
    problem.policy.mode = mode;
    problem.policy.soft_margin_m = 0.04;
    problem.policy.position_scale_m = 0.7;
    problem.policy.weights.attraction = 11.0;
    problem.policy.weights.time_ratio = 7.0;
    problem.integrals.push_back(tracking);
    problem.integrals.push_back(arcLength(2.0, problem.policy.speed_m_s));
    problem.events.push_back({problem.guide.durations_s.sum() * 0.76, tracking});

    if (vary) {
        enum Coordinate { Shift, Exit, Count };
        problem.guide.boundary = Decision::Zero(Count);
        problem.boundary = [](double duration_s, const Decision &extra, BoundaryJet<degree> &jet) {
            const Vector axis = Vector(1, -2, 3).normalized();
            const double phase = duration_s + extra(Shift);
            jet.value.head.col(Position) += std::sin(phase) * axis;
            jet.value.tail.col(Velocity) += extra(Exit) * axis;
            jet.value.cost = extra.squaredNorm();
            jet.columns[Shift].head.col(Position) = std::cos(phase) * axis;
            jet.duration.head = jet.columns[Shift].head;
            jet.columns[Exit].tail.col(Velocity) = axis;
            jet.columns[Shift].cost = 2 * extra(Shift);
            jet.columns[Exit].cost = 2 * extra(Exit);
        };
    }

    // 正负时间坐标都离开零点，内点也偏离正则中心。
    Backend<degree> backend(problem, minimum_s, scale_m);
    Coordinates map(problem.guide, minimum_s, scale_m);
    const Decision decision = Decision::LinSpaced(pieces + problem.guide.points_m.size() + problem.guide.boundary.size(), -0.07, 0.09);
    Decision physical;
    Decision diagonal;
    Decision gradient;
    const auto evaluate = [&](const Decision &input) {
        require(map.decode(input, physical, diagonal), "decode");
        return backend.evaluate(physical, gradient);
    };
    evaluate(decision);
    const Decision analytic = gradient.cwiseProduct(diagonal);
    Variables seed;
    unpack(physical, pieces, seed, problem.guide.boundary.size());
    require(map.encode(seed).isApprox(decision, 1e-12), "coordinate inverse");

    // 中心差分直接穿过生成、泛函、伴随和时间映射。
    constexpr double step = 2e-6;
    constexpr double tolerance = 2e-5;
    double worst = 0.0;
    for (Index axis = 0; axis < decision.size(); ++axis) {
        Decision offset = Decision::Zero(decision.size());
        offset(axis) = step;
        const double upper = evaluate(decision + offset);
        const double lower = evaluate(decision - offset);
        const double numeric = (upper - lower) / (2.0 * step);
        const double error = std::abs(analytic(axis) - numeric) / std::max(1.0, std::abs(numeric));
        worst = std::max(worst, error);
    }
    std::cout << "FD degree=" << degree << " mode=" << static_cast<int>(mode)
              << " variable=" << vary << " pieces=" << pieces << " error=" << worst << std::endl;
    require(worst < tolerance, "coordinate finite difference");
}

/** @brief 对比各深度全量与剔除后的代价、端点、内点和时长偏导。 */
void compareTrees() {
    constexpr double tolerance = 1e-10;
    std::size_t native = 0;
    std::size_t subtrees = 0;
    for (int depth = 0; depth <= max_depth; ++depth) {
        auto problem = zigzag(9, 0.41);
        problem.policy.depth = depth;
        Curve::Gradient fast;
        Curve::Gradient full;
        const auto screened = Objective<degree>(problem).evaluate(problem.guide, fast);
        problem.policy.mode = Mode::FullHull;
        const auto baseline = Objective<degree>(problem).evaluate(problem.guide, full);
        require(fast.head.isApprox(full.head, tolerance) && fast.tail.isApprox(full.tail, tolerance)
                && fast.durations.isApprox(full.durations, tolerance)
                && fast.points.isApprox(full.points, tolerance), "screened adjoint");
        require(std::abs(screened.total() - baseline.total()) <= tolerance * baseline.total()
                && screened.active == baseline.active, "screened cost");
        native += screened.native_skips;
        subtrees += screened.subtree_skips;
    }
    require(native > 0 && subtrees > 0, "inactive hierarchy");
}

/** @brief 覆盖预算退出、无效输入、热启动和严格下降。 */
void solveCases() {
    auto problem = zigzag(4, 0.48);
    Backend<degree> backend(problem, minimum_s, scale_m);
    Budget budget;
    budget.evaluations = 1;
    const auto first = backend.solve(problem.guide, budget);
    require(first.stop == Stop::Evaluations && first.evaluations == 1, "evaluation limit");
    const auto result = backend.solve(problem.guide, Budget{});
    const auto seed = backend.recover(result);
    require(seed && result.cost < first.cost && result.iterations > 0, "joint solve");
    const auto restarted = backend.solve(*seed, budget);
    require(std::abs(restarted.cost - result.cost) < 1e-8, "physical restart");

    // 过期或事件域不足时不得返回伪造的有效解。
    budget.deadline = Timer::now();
    require(!backend.recover(backend.solve(problem.guide, budget)), "expired");
    problem.events.push_back({problem.guide.durations_s.sum() + 1.0, tracking});
    Backend<degree> invalid(problem, minimum_s, scale_m);
    require(!invalid.solve(problem.guide, Budget{}).isValid(), "outside event");
    problem.guide.durations_s(0) = 0.0;
    require(!problem.isValid(), "zero duration");
}

/** @brief 扫描交替长短段，记录两次回代合成后的独立时空残差。
 * @return 所有非空网格均未回退且满足相对误差上限时为真。
 */
bool stressCoupling() {
    std::cout << std::setprecision(12)
              << "degree,pieces,ratio,relative_shift,symmetry,spatial,temporal\n";
    for (Index pieces : {8, 64, 256, 1024}) {
        for (double ratio : {1.0, 4.0, 16.0, 40.0, 160.0}) {
            const auto error = coupledResidual(pieces, 1.0, ratio);
            if (!error || !error->isValid()) {
                return false;
            }
            std::cout << degree << ',' << pieces << ',' << ratio << ',' << error->damping << ','
                      << error->symmetry << ',' << error->spatial << ',' << error->temporal << '\n';
        }
    }
    return true;
}

}  // namespace motion_planner::optimization::comparison

/** @brief 执行无 ROS 的完整离线后端数值回归。
 * @param argc 包含进程名的参数数目。
 * @param argv 进程持有的非空参数，仅读取到测试结束。
 * @return 全部断言通过返回零，其余返回非零。
 */
int main(int argc, char **argv) {
    using namespace motion_planner::optimization;
    using namespace motion_planner::optimization::comparison;
    try {
        enum Argument { Program, Flag, Count };
        if (argc == Count && std::string(argv[Flag]) == "--stress") {
            return stressCoupling() ? 0 : 1;
        }
        if (argc != Flag) {
            return 2;
        }
        for (Mode mode : {Mode::Dense, Mode::FullHull, Mode::Hierarchical}) {
            differentiate(mode, 1);
            differentiate(mode, 5);
            differentiate(mode, 1, true);
            differentiate(mode, 5, true);
        }
        compareTrees();
        solveCases();
        require(checkScaling(), "coordinate scaling");
        require(checkCoupling(), "coupled metric");
        require(checkMetric(), "structured metric");
        require(checkTiming(), "timing");
        require(checkWolfe(), "weak Wolfe expansion");
        require(checkTimedGuide(), "timed guide");
        require(checkUntimedGuide(), "path allocation");
        require(checkWarmTime(), "warm timing");
        require(checkFallback(), "verified fallback");
        require(checkEnergyGoal(), "energy goal");
        require(checkStability(), "stable exit");
        require(checkContinuation(), "stitch and cut");
        require(checkWitnesses(), "hull validation");
    } catch (const std::exception &error) {
        std::cerr << error.what() << std::endl;
        return 1;
    }
    return 0;
}
