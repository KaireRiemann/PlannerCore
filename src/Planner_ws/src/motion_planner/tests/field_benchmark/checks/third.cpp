#include "curvature/trust.hpp"
#include "curvature/woodbury.hpp"
#include <Eigen/Cholesky>
#include <iostream>

namespace forest {
namespace {
/** @brief 用有相关列的确定性载荷对照完整稠密求解，验证正定性及小系统公式。 */
void checkWoodbury() {
    constexpr int variables = 7;
    constexpr int rank = 3;
    constexpr double tolerance = 1e-10;
    const Eigen::MatrixXd loads = Eigen::MatrixXd::NullaryExpr(variables, rank, [](int row, int column) {
        return std::sin(row + column);
    });
    const Eigen::MatrixXd inverse = Eigen::VectorXd::LinSpaced(variables, 1, variables).asDiagonal();
    const opt::Decision input = opt::Decision::LinSpaced(variables, -1, 1);
    const auto updated = woodbury(loads, inverse * loads, inverse * input);

    // 用原始正定模型加上 UUᵀ 直接解，避免复用被测分解。
    Eigen::MatrixXd model = inverse.diagonal().cwiseInverse().asDiagonal();
    model += loads * loads.transpose();
    const opt::Decision expected = model.llt().solve(input);
    if (!updated.isApprox(expected, tolerance) || !(updated.dot(input) > 0)) {
        throw std::runtime_error("Woodbury mismatch");
    }
}

/** @brief 验证过大初步被拒绝、预算守恒和时长目标收敛。 */
void checkTrust() {
    opt::Variables seed;
    seed.points_m.resize(0, opt::Vector::RowsAtCompileTime);
    seed.durations_s = opt::Decision::Ones(1);
    const opt::Coordinates coordinates(seed, opt::SolveOptions{}.minimum_s, 1);
    constexpr double target_s = 1.1;
    constexpr double weight = 100;
    int calls = 0;
    const auto evaluate = [&](const opt::Decision &point, opt::Decision &gradient) {
        ++calls;
        const opt::Decision delta = point.array() - target_s;
        gradient = weight * delta;
        return 0.5 * weight * delta.squaredNorm();
    };

    // 回调只看单调下降的接受点，任何拒绝步进入窗口都应报错。
    double best = std::numeric_limits<double>::infinity();
    const auto accept = [&](const opt::Solution &step) -> std::optional<opt::Stop> {
        if (step.cost > best) {
            throw std::runtime_error("rejected trial reached observer");
        }
        best = step.cost;
        return std::nullopt;
    };
    TrustStats stats;
    const auto result = trustMinimize(coordinates, coordinates.encode(seed), {}, evaluate, accept, {}, stats);
    constexpr double cost_tolerance = 1e-10;
    if (!stats.rejects || !stats.shrinks || calls != result.evaluations || !(best < cost_tolerance)) {
        throw std::runtime_error("trust region mismatch");
    }
}
}
}

/** @brief 独立验证低秩逆和信赖域接受规则。
 * @return 通过返回零，失败报告异常并返回非零。
 */
int main() {
    try {
        forest::checkWoodbury();
        forest::checkTrust();
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
