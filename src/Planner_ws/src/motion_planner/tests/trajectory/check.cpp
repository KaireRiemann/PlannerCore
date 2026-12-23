#include "fixture.hpp"
#include <limits>

namespace checks {

/** @brief 直接在分段幂基上组装全约束系统，用长双精度求解，不复用 B 样条算法。
 * @param data 三维夹持样本，时长单位秒。
 * @return 每段归一化升幂系数，按段串联。
 */
Eigen::MatrixXd denseReference(const Fixture &data) {
    using Dense = Eigen::Matrix<long double, Eigen::Dynamic, Eigen::Dynamic>;
    constexpr int order = degree + 1;
    const int pieces = data.times_s.size();
    const int unknowns = pieces * order;
    Dense system = Dense::Zero(unknowns, unknowns);
    Dense rhs = Dense::Zero(unknowns, dimension);
    int row = 0;

    // 左端仅一个幂次有贡献，右端累加全部高阶项，物理导数均含 h^(-r)。
    const auto add = [&](int piece, int rank, bool right, int sign) {
        const int last = right ? degree : rank;
        for (int power = rank; power <= last; ++power) {
            long double weight = sign;
            for (int index = 0; index < rank; ++index) {
                weight *= (power - index) / static_cast<long double>(data.times_s(piece));
            }
            system(row, piece * order + power) = weight;
        }
    };

    // 端点约束和相邻段在每个内点的两侧插值及一至 p−1 阶连续约束。
    for (int rank = 0; rank < derivative; ++rank) {
        add(0, rank, false, 1);
        rhs.row(row++) = data.head.col(rank).transpose().cast<long double>();
        add(pieces - 1, rank, true, 1);
        rhs.row(row++) = data.tail.col(rank).transpose().cast<long double>();
    }
    for (int piece = 1; piece < pieces; ++piece) {
        add(piece - 1, 0, true, 1);
        rhs.row(row++) = data.points.row(piece - 1).cast<long double>();
        add(piece, 0, false, 1);
        rhs.row(row++) = data.points.row(piece - 1).cast<long double>();
        for (int rank = 1; rank < degree; ++rank) {
            add(piece - 1, rank, true, 1);
            add(piece, rank, false, -1);
            ++row;
        }
    }
    return system.partialPivLu().solve(rhs).cast<double>();
}

enum class Objective { Linear, Sampled, Energy };
constexpr double sample_phase = 0.375;

/** @brief 在同一实例上反复生成以验证网格切换和缓存复用。
 * @param[in,out] trajectory 被测工作区。
 * @param data 当前扰动后的输入。
 * @param kind 线性系数代价、采样状态平方和或高阶导数平方积分。
 * @return 标量目标值，线性代价在归一化系数空间定义。
 */
double objective(Trajectory &trajectory, const Fixture &data, Objective kind) {
    trajectory.generate(data.points, data.head, data.tail, data.times_s);
    if (kind == Objective::Energy) {
        Gradient gradient;
        return minimumEnergy(trajectory, gradient);
    }
    if (kind == Objective::Sampled) {
        double sum = 0.0;
        for (Eigen::Index piece = 0; piece < data.times_s.size(); ++piece) {
            sum += trajectory.evaluate(piece, sample_phase, derivative).squaredNorm();
        }
        return sum;
    }

    // 线性目标同时包含系数和显式时长两条路径。
    double value = data.direct.dot(data.times_s);
    for (std::size_t piece = 0; piece < data.partials.size(); ++piece) {
        const auto &block = trajectory.normalizedCoefficients()[piece];
        value += (block.array() * data.partials[piece].array()).sum();
    }
    return value;
}

/** @brief 对每个标量独立做四阶中心差分，避免方向导数掩盖错列。
 * @param[in,out] input 可扰动的连续输入，退出前恢复原值。
 * @param analytic 同形的解析偏导。
 * @param evaluate 使用当前输入重新求解并返回标量目标。
 * @return 该组输入按无穷范数归一化的最大误差。
 */
template<class Input, class Analytic, class Function>
double difference(Input &input, const Analytic &analytic, Function evaluate) {
    Eigen::MatrixXd numerical(input.rows(), input.cols());
    const double relative_step = std::pow(std::numeric_limits<double>::epsilon(), 0.2);
    for (Eigen::Index index = 0; index < input.size(); ++index) {
        const double original = input(index);
        const double step = relative_step * std::max(1.0, std::abs(original));
        const auto at = [&](int offset) {
            input(index) = original + offset * step;
            return evaluate();
        };
        const double inner = at(1) - at(-1);
        const double outer = at(2) - at(-2);
        numerical(index) = (8.0 * inner - outer) / (12.0 * step);
        input(index) = original;
    }
    return error(analytic, numerical);
}

/** @brief 检查所有内点、端点各阶导数及每段时长的偏导，包括等距网格的独立扰动。
 * @param[in,out] trajectory 被测工作区。
 * @param data 待扰动的样本副本。
 * @param kind 要校验的目标类型。
 * @return 各组差分误差的最大值。
 */
double gradients(Trajectory &trajectory, Fixture data, Objective kind) {
    trajectory.generate(data.points, data.head, data.tail, data.times_s);
    Gradient analytic;
    if (kind == Objective::Energy) {
        minimumEnergy(trajectory, analytic);
    } else if (kind == Objective::Sampled) {
        Blocks partials(data.partials.size(), Trajectory::Coefficients::Zero());
        Eigen::VectorXd direct = Eigen::VectorXd::Zero(data.times_s.size());
        for (Eigen::Index piece = 0; piece < data.times_s.size(); ++piece) {
            const auto state = trajectory.evaluate(piece, sample_phase, derivative);
            trajectory.addSampleGradient(piece, sample_phase, derivative, 2.0 * state, partials, direct);
        }
        trajectory.backward(partials, direct, analytic);
    } else {
        trajectory.backward(data.partials, data.direct, analytic);
    }

    // 固定代价种子，每次扰动均重新生成轨迹。
    const auto evaluate = [&]() {
        return objective(trajectory, data, kind);
    };
    return std::max({difference(data.points, analytic.points, evaluate),
                     difference(data.head, analytic.head, evaluate),
                     difference(data.tail, analytic.tail, evaluate),
                     difference(data.times_s, analytic.durations, evaluate)});
}

/** @brief 检查未生成、非法网格、失败后旧结果、越界采样和反传尺寸错误。
 * @return 所有非法调用均被拦截时为真。
 */
bool rejectsInvalid() {
    Trajectory trajectory;
    auto data = sample(3, Mesh::Uniform);
    const auto rejected = [](auto action) {
        try {
            action();
        } catch (const std::logic_error &) {
            return true;
        }
        return false;
    };
    const auto read = [&]() {
        trajectory.controls();
    };
    const auto generate = [&]() {
        trajectory.generate(data.points, data.head, data.tail, data.times_s);
    };
    if (!rejected(read)) {
        return false;
    }

    // 有效结果之后强制失败，检查是否仍能读取旧缓存。
    generate();
    data.times_s(0) = 0.0;
    if (!rejected(generate) || !rejected(read)) {
        return false;
    }
    data = sample(3, Mesh::Varied);
    generate();
    Gradient output;
    data.partials.pop_back();
    const bool invalid_phase = rejected([&]() {
        trajectory.evaluate(0, 1.1);
    });
    const bool invalid_partials = rejected([&]() {
        trajectory.backward(data.partials, data.direct, output);
    });
    data.head.conservativeResize(dimension, derivative - 1);
    return invalid_phase && invalid_partials && rejected(generate) && rejected(read);
}

/** @brief 对每个内部结点直接比较两侧 C^(p−1) 连续性。
 * @param trajectory 已生成的三维轨迹。
 * @return 所有结点和物理时间导数的最大缩放误差，单段返回零。
 */
double continuityError(const Trajectory &trajectory) {
    double maximum = 0.0;
    for (Eigen::Index piece = 1; piece < trajectory.durations().size(); ++piece) {
        for (int rank = 0; rank < degree; ++rank) {
            const auto left = trajectory.evaluate(piece - 1, 1.0, rank);
            const auto right = trajectory.evaluate(piece, 0.0, rank);
            maximum = std::max(maximum, error(left, right));
        }
    }
    return maximum;
}

/** @brief 独立验证幂基系数、内点连续性、三类目标梯度及边界错误处理。
 * @return 全部满足门限返回零，失败抛出带误差名称的异常。
 */
int run() {
    constexpr double coefficient_limit = 1e-11;
    constexpr double continuity_limit = 1e-10;
    constexpr double gradient_limit = 1e-7;
    if (!rejectsInvalid()) {
        throw std::runtime_error("invalid input accepted");
    }
    Trajectory trajectory;
    std::cout << "degree,pieces,uniform,dense,continuity,linear_fd,sampled_fd,energy_fd\n";
    for (int pieces : {1, 2, 3, 4, 5, 8, 13}) {
        for (Mesh mesh : {Mesh::Uniform, Mesh::Varied}) {
            const auto data = sample(pieces, mesh, base_seed + pieces);
            trajectory.generate(data.points, data.head, data.tail, data.times_s);
            require("reduction", std::abs(trajectory.reducedRows() - (pieces - 1)), 0.0);
            const auto expected = denseReference(data);
            double dense = 0.0;
            for (int piece = 0; piece < pieces; ++piece) {
                const auto block = expected.middleRows(piece * (degree + 1), degree + 1);
                dense = std::max(dense, error(trajectory.normalizedCoefficients()[piece], block));
            }
            const double continuity = continuityError(trajectory);

            // 三种目标走不同的反传路径，分别设限。
            const double linear = gradients(trajectory, data, Objective::Linear);
            const double sampled = gradients(trajectory, data, Objective::Sampled);
            const double energy = gradients(trajectory, data, Objective::Energy);
            std::cout << degree << ',' << pieces << ',' << (mesh == Mesh::Uniform) << ','
                      << dense << ',' << continuity << ',' << linear << ',' << sampled << ',' << energy << '\n';
            require("dense", dense, coefficient_limit);
            require("continuity", continuity, continuity_limit);
            require("linear gradient", linear, gradient_limit);
            require("sample gradient", sampled, gradient_limit);
            require("energy gradient", energy, gradient_limit);
        }
    }
    return 0;
}

}  // namespace checks

/** @brief 执行指定次数的独立数值回归。
 * @return 全部通过返回零，异常终止时测试失败。
 */
int main() {
    return checks::run();
}
