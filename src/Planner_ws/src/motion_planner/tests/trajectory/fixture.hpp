#pragma once

#include <motion_planner/trajectory/minimum_energy.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string>

namespace checks {

constexpr int dimension = 3;
constexpr int degree = NUBS_DEGREE;
constexpr int derivative = (degree + 1) / 2;
constexpr unsigned base_seed = 20261223;
using Trajectory = motion_planner::trajectory::NUBSTrajectory<dimension, degree>;
using Blocks = Trajectory::Blocks;
using Gradient = Trajectory::Gradient;

enum class Mesh { Uniform, Varied, Stress };

struct Fixture {
    Eigen::MatrixXd points;
    Eigen::MatrixXd head;
    Eigen::MatrixXd tail;
    Eigen::VectorXd times_s;
    Blocks partials;
    Eigen::VectorXd direct;

    /** @brief 检查测试输入是否具备完整的三维夹持条件和代价种子。
     * @return 行列数、时长与种子合法时为真。
     */
    bool isValid() const {
        return times_s.size() > 0 && times_s.minCoeff() > 0.0 && times_s.allFinite()
            && points.rows() == times_s.size() - 1 && points.cols() == dimension && points.allFinite()
            && head.rows() == dimension && head.cols() == derivative && head.allFinite()
            && tail.rows() == dimension && tail.cols() == derivative && tail.allFinite()
            && partials.size() == static_cast<std::size_t>(times_s.size())
            && std::all_of(partials.begin(), partials.end(), [](const auto &block) {
                return block.allFinite();
            }) && direct.size() == times_s.size() && direct.allFinite();
    }
};

/** @brief 固定种子构造非零端点状态和独立线性代价，全部实现共享同一份数据。
 * @param pieces 正段数。
 * @param mesh 等距、一般不等距或交替长短段。
 * @param seed 伪随机种子。
 * @return 以秒和米为基础单位的完整样本；生成异常则抛错。
 */
inline Fixture sample(int pieces, Mesh mesh, unsigned seed = base_seed) {
    std::mt19937 random(seed);
    std::uniform_real_distribution<double> distribution(-1.0, 1.0);
    const auto draw = [&]() {
        return distribution(random);
    };
    Fixture data;
    data.points = Eigen::MatrixXd::NullaryExpr(pieces - 1, dimension, draw);
    data.head = Eigen::MatrixXd::NullaryExpr(dimension, derivative, draw);
    data.tail = Eigen::MatrixXd::NullaryExpr(dimension, derivative, draw);
    data.direct = Eigen::VectorXd::NullaryExpr(pieces, draw);

    // 保持同一批状态和种子，只改变时间网格。压力网格跨越原版的回退界限。
    data.partials.resize(pieces);
    for (auto &block : data.partials) {
        block = Trajectory::Coefficients::NullaryExpr(draw);
    }
    constexpr double nominal_s = 1.25;
    constexpr double jitter_s = 0.75;
    constexpr double long_s = 16.0;
    constexpr double short_s = 0.1;
    data.times_s.setConstant(pieces, nominal_s);
    for (int piece = 0; piece < pieces; ++piece) {
        if (mesh == Mesh::Varied) {
            data.times_s(piece) += jitter_s * draw();
        } else if (mesh == Mesh::Stress) {
            data.times_s(piece) = piece % 2 == 0 ? short_s : long_s;
        }
    }
    if (!data.isValid()) {
        throw std::runtime_error("invalid fixture");
    }
    return data;
}

/** @brief 比较矩阵或向量，接近零时使用绝对误差下限。
 * @param actual 被测结果。
 * @param expected 参照结果，形状与被测结果相同。
 * @return 最大元素绝对误差除以 max(1,参照最大绝对值)，非有限数抛异常。
 */
template<class Actual, class Expected>
double error(const Actual &actual, const Expected &expected) {
    if (actual.rows() != expected.rows() || actual.cols() != expected.cols()
        || !actual.allFinite() || !expected.allFinite()) {
        throw std::runtime_error("invalid result");
    }
    if (actual.size() == 0) {
        return 0.0;
    }
    return (actual - expected).cwiseAbs().maxCoeff() / std::max(1.0, expected.cwiseAbs().maxCoeff());
}

/** @brief 校验误差上限，不依赖 Release 构建禁用的断言。
 * @param label 误差名称。
 * @param value 实测无量纲误差。
 * @param limit 允许的最大误差，含上界。
 */
inline void require(const char *label, double value, double limit) {
    if (!(value <= limit)) {
        std::cerr << label << " = " << value << " > " << limit << '\n';
        throw std::runtime_error(label);
    }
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
        const auto start = std::chrono::steady_clock::now();
        for (int repetition = 0; repetition < count; ++repetition) {
            sink = operation();
        }
        const auto end = std::chrono::steady_clock::now();
        times.push_back(std::chrono::duration<double, std::micro>(end - start).count() / count);
    }
    if (!std::isfinite(sink)) {
        throw std::runtime_error("invalid timing");
    }
    std::sort(times.begin(), times.end());
    return times.at(batches / 2);
}

}  // namespace checks
