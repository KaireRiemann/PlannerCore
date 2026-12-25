#include "dense.hpp"
#include <motion_planner/trajectory/spatial_hessian.hpp>
#include <chrono>
#include <iomanip>

namespace checks {

using namespace motion_planner::trajectory;
using Operator = SpatialHessian<dimension, degree>;
using Rows = Trajectory::Rows;
using Clock = std::chrono::steady_clock;

/** @brief 独立求解全约束幂基系统，再由界面两侧的最高阶物理导数求能量梯度。
 * @param data 非均匀网格下的插值数据。
 * @return 每个内部位置的能量偏导数。
 */
Rows denseGradient(const Fixture &data) {
    const auto powers = denseReference(data);
    Rows result(data.points.rows(), dimension);
    constexpr double sign = derivative % 2 == 1 ? 2.0 : -2.0;
    Eigen::RowVector3d previous = Eigen::RowVector3d::Zero();
    for (Eigen::Index piece = 0; piece < data.times_s.size(); ++piece) {
        double scale = sign;
        for (int power = 1; power <= degree; ++power) {
            scale *= power / data.times_s(piece);
        }
        const Eigen::RowVector3d current = scale * powers.row(piece * (degree + 1) + degree);
        if (piece > 0) {
            result.row(piece - 1) = previous - current;
        }
        previous = current;
    }
    return result;
}

/** @brief 用两端夹持 Green 核的闭式多项式逐对累加，独立复核未加阻尼的逆作用。
 * @param times_s 各段秒数。
 * @param load 每行一个结点力。
 * @return 物理位置响应，含平方积分 Hessian 的二分之一因子。
 */
Rows inverseReference(const Eigen::VectorXd &times_s, const Rows &load) {
    const long double total = times_s.cast<long double>().sum();
    std::vector<long double> knots;
    long double elapsed = 0.0L;
    for (Eigen::Index row = 0; row < load.rows(); ++row) {
        elapsed += times_s(row);
        knots.push_back(elapsed / total);
    }
    long double scale = std::pow(total, degree) / 2.0L;
    for (int term = 1; term < derivative; ++term) {
        scale /= term * term;
    }

    // 对 x≤y，核为 [x(1-y)]^s 乘以关于 y-x 和 x(1-y) 的正系数多项式。
    Eigen::Matrix<long double, Eigen::Dynamic, dimension> result(load.rows(), dimension);
    result.setZero();
    for (Eigen::Index row = 0; row < load.rows(); ++row) {
        for (Eigen::Index column = 0; column <= row; ++column) {
            const auto span = knots[row] - knots[column];
            const auto product = knots[column] * (1.0L - knots[row]);
            long double sum = 0.0L;
            long double binomial = 1.0L;
            for (int term = 0; term < derivative; ++term) {
                sum += binomial * std::pow(span, derivative - 1 - term)
                    * std::pow(product, derivative + term) / (derivative + term);
                binomial *= static_cast<long double>(derivative - 1 - term) / (term + 1);
            }
            result.row(row) += scale * sum * load.row(column).cast<long double>();
            if (column != row) {
                result.row(column) += scale * sum * load.row(row).cast<long double>();
            }
        }
    }
    return result.cast<double>();
}

/** @brief 统计多次预热后的单次中位耗时。
 * @param count 每批运行次数。
 * @param operation 返回一个可观察标量的同步计算。
 * @return 九批计时的单次微秒中位数。
 */
template<class Function>
double measure(int count, Function operation) {
    constexpr int batches = 9;
    std::vector<double> times;
    volatile double sink = operation();
    for (int batch = 0; batch < batches; ++batch) {
        const auto start = Clock::now();
        for (int repetition = 0; repetition < count; ++repetition) {
            sink = operation();
        }
        const auto end = Clock::now();
        times.push_back(std::chrono::duration<double, std::micro>(end - start).count() / count);
    }
    if (!std::isfinite(sink)) {
        throw std::runtime_error("invalid timing");
    }
    std::sort(times.begin(), times.end());
    return times.at(batches / 2);
}

/** @brief 检查两种算子的解析精度、梯度差分、受力响应和正则化残差。
 * @param pieces 正段数。
 * @param mesh 网格类型。
 * @param label 网格名。
 * @param timing 是否重复计时。
 */
void compare(int pieces, Mesh mesh, const char *label, bool timing) {
    constexpr int dense_limit = 13;
    constexpr double perturbation = 1e-3;
    const auto data = sample(pieces, mesh);
    const Rows direction = sample(pieces, mesh, base_seed + 1).points;
    Trajectory curve;
    const auto gradient = [&](double step) {
        curve.generate(data.points + step * direction, data.head, data.tail, data.times_s);
        Gradient output;
        minimumEnergy(curve, output);
        return output.points;
    };
    const Rows numeric = (gradient(perturbation) - gradient(-perturbation)) / (2.0 * perturbation);
    auto variation = data;
    variation.head.setZero();
    variation.tail.setZero();
    variation.points = direction;
    const Rows reference = pieces <= dense_limit ? denseGradient(variation) : numeric;
    const Rows green = inverseReference(data.times_s, direction);
    curve.generate(data.points, data.head, data.tail, data.times_s);

    // 对照无阻尼与同一物理阻尼，原系统拒绝时仍记录状态和有阻尼结果。
    for (const auto form : {EnergyForm::Jump, EnergyForm::Gram}) {
        Operator matrix;
        const EnergyMetric exact{form, 1.0, 0.0};
        matrix.assemble(curve, exact);
        const Rows product = matrix.apply(direction);
        const Rows dual = matrix.apply(data.points);
        const double symmetry = std::abs((direction.array() * dual.array()).sum()
            - (data.points.array() * product.array()).sum()) / std::max(1.0, direction.norm() * dual.norm());
        const double forward = error(product, reference);
        const double finite = error(product, numeric);
        const bool stress = mesh == Mesh::Stress;
        require("forward", forward, stress ? 1e-5 : 1e-8);
        require("gradient difference", finite, stress ? 1e-5 : 1e-8);
        require("symmetry", symmetry, stress ? 1e-6 : 1e-10);
        if (pieces > 1 && !((direction.array() * product.array()).sum() > 0.0)) {
            throw std::runtime_error("non-positive quadratic form");
        }
        const auto response = matrix.solveUndamped(direction);
        const double inverse = error(response.values, green);
        require("inverse", inverse, response.used_green ? 1e-11 : 1e-5);
        if (response.used_green && pieces <= dense_limit && !stress) {
            throw std::runtime_error("unexpected fallback on short grid");
        }

        constexpr int batch_size = 2048;
        const int count = std::max(2, batch_size / pieces);
        const double unshifted_us = timing ? measure(count, [&]() {
            return matrix.solveUndamped(direction).values.sum();
        }) : 0.0;

        // 以最短段时间自然尺度构造与能量同量纲的阻尼，检查正逆作用闭环。
        const double shift = std::pow(data.times_s.minCoeff(), -degree);
        const EnergyMetric damped{form, 1.0, shift};
        const auto rebuild = [&]() {
            matrix.assemble(curve, damped);
            matrix.factor();
            return shift;
        };
        rebuild();
        const Rows recovered = matrix.solve(matrix.apply(direction));
        const double residual = error(recovered, direction);
        require("shifted inverse", residual, stress ? 1e-5 : 1e-8);

        std::cout << degree << ',' << pieces << ',' << label << ','
                  << (form == EnergyForm::Jump ? "jump" : "gram") << ',' << forward << ',' << finite
                  << ',' << symmetry << ',' << (response.used_green ? "green" : "band") << ','
                  << inverse << ',' << residual;
        if (timing) {
            std::cout << ',' << unshifted_us << ',' << measure(count, rebuild)
                      << ',' << measure(count, [&]() { return matrix.apply(direction).sum(); })
                      << ',' << measure(count, [&]() { return matrix.solve(direction).sum(); });
        }
        std::cout << '\n';
    }
}

/** @brief 检查混合权重、旧网格快照、空算子及失败后禁止回代。 */
void contracts() {
    const auto data = sample(8, Mesh::Varied);
    Trajectory curve;
    curve.generate(data.points, data.head, data.tail, data.times_s);
    Operator jump;
    Operator gram;
    constexpr double weight = 0.02;
    constexpr double shift = 10.0;
    jump.assemble(curve, {EnergyForm::Jump, weight, shift});
    gram.assemble(curve, {EnergyForm::Gram, weight, shift});
    jump.factor();
    gram.factor();
    const Rows load = data.points;
    const Rows response = gram.solve(load);

    // 更换原始曲线的网格，不允许改变已独立持有的度量。
    curve.generate(data.points, data.head, data.tail, 2.0 * data.times_s);
    require("inverse agreement", error(jump.solve(load), response), 1e-10);
    require("product agreement", error(jump.apply(load), gram.apply(load)), 1e-10);
    require("snapshot", error(gram.apply(response), load), 1e-10);
    try {
        gram.assemble(curve, {EnergyForm::Gram, weight, -shift});
        throw std::logic_error("negative shift accepted");
    } catch (const std::invalid_argument &) {
        // 失败后下面必须拒绝旧因子。
    }
    try {
        gram.solve(load);
        throw std::logic_error("stale snapshot");
    } catch (const std::invalid_argument &) {
        return;
    }
}

}  // namespace checks

/** @brief 运行固定种子的空间能量回归，可选长网格性能测试。
 * @param argc 参数总数。
 * @param argv 只读进程参数，调用期间有效。
 * @return 全部通过为零，输入错误或数值断言失败为非零。
 */
int main(int argc, char **argv) {
    using namespace checks;
    enum Argument { Program, Flag, Count };
    const bool timing = argc == Count && std::string(argv[Flag]) == "--timing";
    if (!timing && argc != Flag) {
        return 2;
    }
    std::cout << std::setprecision(12) << "degree,pieces,mesh,form,forward_error,fd_error,symmetry,"
        "inverse_status,inverse_error,damped_error";
    if (timing) {
        std::cout << ",unshifted_us,build_factor_us,apply_us,solve_us";
    }
    std::cout << '\n';
    try {
        contracts();
        for (int pieces : {1, 2, 3, 4, 5, 8, 13, 16, 32, 64, 128, 256, 512, 1024}) {
            if (!timing && pieces > 128) {
                break;
            }
            compare(pieces, Mesh::Uniform, "uniform", timing);
            compare(pieces, Mesh::Varied, "varied", timing);
            compare(pieces, Mesh::Stress, "stress", timing);
        }
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
