#include "fixture.hpp"

#include <nubs/compact.hpp>
#include <array>
#include <chrono>
#include <iomanip>
#include <type_traits>

namespace checks {

using Original = nubs::NUBSTrajectoryT<dimension, derivative>;
using Block = nubs::BlockTrajectory<derivative>;

/** @brief 统一三种实现的调用范围，原版延迟提取的开销归入生成阶段。 */
template<class Curve>
class Runner {
    Curve curve_;
    Gradient gradient_;
    Eigen::MatrixXd points_;
    Eigen::VectorXd durations_;

public:
    Eigen::MatrixXd controls;

    /** @brief 用同一批物理输入完成插值和升幂系数提取。
     * @param data 夹持输入，时间单位秒。
     * @return 借用升幂系数至下次调用；原版通用核另保留控制点。
     */
    const Blocks &generate(const Fixture &data) {
        if constexpr (std::is_same_v<Curve, Original>) {
            curve_.generate(data.points, data.head, data.tail, data.times_s, controls);
        } else {
            curve_.generate(data.points, data.head, data.tail, data.times_s);
        }
        return curve_.normalizedCoefficients();
    }

    /** @brief 执行通用偏导反传，不重新生成。
     * @param data 包含归一化偏导与独立时间项的原输入。
     */
    void backward(const Fixture &data) {
        if constexpr (std::is_same_v<Curve, Trajectory>) {
            curve_.backward(data.partials, data.direct, gradient_);
        } else {
            curve_.backward(data.partials, data.direct, points_, durations_);
        }
    }

    /** @brief 同时求最小导数能量及内点和时间梯度。
     * @return 物理时间上的导数平方积分，新核额外求出端点梯度。
     */
    double energy() {
        if constexpr (std::is_same_v<Curve, Trajectory>) {
            return minimumEnergy(curve_, gradient_);
        } else {
            double value = 0.0;
            curve_.getEnergyAndEndpointGrad(value, points_, durations_);
            return value;
        }
    }

    /** @brief 读取最近一次反传的路点偏导。
     * @return 借用至下一次求解。
     */
    const auto &points() const {
        if constexpr (std::is_same_v<Curve, Trajectory>) {
            return gradient_.points;
        } else {
            return points_;
        }
    }

    /** @brief 读取最近一次反传的段时长偏导。
     * @return 单位为代价每秒，借用至下一次求解。
     */
    const Eigen::VectorXd &times() const {
        if constexpr (std::is_same_v<Curve, Trajectory>) {
            return gradient_.durations;
        } else {
            return durations_;
        }
    }

    /** @brief 读取已完成生成的曲线供控制点和回退状态检查。
     * @return 借用至当前测试实例析构。
     */
    const Curve &curve() const {
        return curve_;
    }
};

/** @brief 逐段比较原通用核与新核的实际采样，同时对比物理导数偏导累加。
 * @param current 新核，已完成生成。
 * @param original 原版通用核，使用同一输入。
 * @return 各阶状态与归一化、时间偏导误差的最大值。
 */
double samples(const Trajectory &current, const Original &original) {
    const int pieces = current.durations().size();
    Blocks actual(pieces, Trajectory::Coefficients::Zero());
    Blocks expected = actual;
    Eigen::VectorXd direct = Eigen::VectorXd::Zero(pieces);
    Eigen::VectorXd reference = direct;
    const auto seed = Trajectory::State::Ones();
    double maximum = 0.0;

    // 覆盖左右极限和内部求积点，累加位置至平滑代价所用阶数的导数偏导。
    for (int piece = 0; piece < pieces; ++piece) {
        for (double phase : {0.0, 0.25, 0.5, 0.75, 1.0}) {
            for (int rank = 0; rank <= derivative; ++rank) {
                const auto value = current.evaluate(piece, phase, rank);
                maximum = std::max(maximum, error(value, original.evaluatePiece(piece, phase, rank)));
                current.addSampleGradient(piece, phase, rank, seed, actual, direct);
                original.addSampleGradient(piece, phase, rank, seed, expected, reference);
            }
        }
        maximum = std::max(maximum, error(actual[piece], expected[piece]));
    }
    return std::max(maximum, error(direct, reference));
}

/** @brief 在相同输入上逐段比较系数，同时校验两类目标的解析梯度。
 * @param data 物理输入与固定偏导。
 * @param mesh 时间分布名称，写入 CSV。
 * @param name 原版实现名称。
 * @param limit 单项误差上限。
 * @return 新旧实现各项偏差的最大值。
 */
template<class Reference>
double compare(const Fixture &data, const char *mesh, const char *name, double limit) {
    Runner<Trajectory> current;
    Runner<Reference> baseline;
    const auto &actual = current.generate(data);
    const auto &expected = baseline.generate(data);
    double coefficients = 0.0;
    for (std::size_t piece = 0; piece < actual.size(); ++piece) {
        coefficients = std::max(coefficients, error(actual[piece], expected.at(piece)));
    }

    // 控制点只由原通用核公开，块实现报告是否已回退至通用核。
    std::cout << degree << ',' << data.times_s.size() << ',' << mesh << ',' << name << ',';
    double controls = 0.0;
    double sampling = 0.0;
    if constexpr (std::is_same_v<Reference, Original>) {
        controls = error(current.curve().controls(), baseline.controls);
        sampling = samples(current.curve(), baseline.curve());
        std::cout << "0," << controls << ',' << sampling;
    } else {
        std::cout << baseline.curve().usesFallback() << ",,";
    }

    // 先保存任意线性代价的差异，再覆盖输出区计算能量与梯度。
    current.backward(data);
    baseline.backward(data);
    const double points = error(current.points(), baseline.points());
    const double times = error(current.times(), baseline.times());
    const double value = current.energy();
    const double reference = baseline.energy();
    const double energy = std::abs(value - reference) / std::max(1.0, std::abs(reference));
    const double energy_points = error(current.points(), baseline.points());
    const double energy_times = error(current.times(), baseline.times());
    std::cout << ',' << coefficients << ',' << points << ',' << times << ',' << energy
              << ',' << energy_points << ',' << energy_times << '\n';
    require("energy", energy, limit);
    return std::max({controls, sampling, coefficients, points, times, energy, energy_points, energy_times});
}

/** @brief 运行单段、整块、残块以及长轨迹的双基线精度对照。
 * @return 所有路点、系数和梯度通过门限时返回零。
 */
int accuracy() {
    constexpr double regular_limit = 1e-9;
    constexpr double stress_limit = 1e-6;
    std::cout << "degree,pieces,mesh,baseline,fallback,controls,sampling,coefficients,points,times,"
                 "energy,energy_points,energy_times\n";
    for (int pieces : {1, 2, 3, 4, 5, 6, 7, 8, 13, 16, 32, 64, 128, 256, 1024}) {
        for (Mesh mesh : {Mesh::Uniform, Mesh::Varied, Mesh::Stress}) {
            const auto data = sample(pieces, mesh, base_seed + pieces);
            const char *label = mesh == Mesh::Uniform ? "uniform" : "varied";
            if (mesh == Mesh::Stress) {
                label = "stress";
            }
            const double limit = mesh == Mesh::Stress ? stress_limit : regular_limit;
            require("block", compare<Block>(data, label, "block", limit), limit);
            require("original", compare<Original>(data, label, "original", limit), limit);
        }
    }
    return 0;
}

enum class Stage { Generate, Backward, Energy, Combined };
constexpr int batches = 9;
using Samples = std::array<double, batches>;
volatile double checksum = 0.0;

/** @brief 单批次均摊计时，预热与分配在计时区之外。
 * @param stage 生成、通用反传、能量梯度或生成加通用反传。
 * @param data 样本副本，各实现迭代使用相同的时间和路点序列。
 * @param change_time 每轮改变一段时长以强制重新分解。
 * @param repetitions 正迭代数。
 * @return 平均每次调用耗时，单位微秒。
 */
template<class Curve>
double measure(Stage stage, Fixture data, bool change_time, int repetitions) {
    Runner<Curve> runner;
    runner.generate(data);
    runner.backward(data);
    runner.energy();
    constexpr double perturbation = 1e-3;
    const double original_s = data.times_s(0);
    const double position_m = data.head(0, 0);

    // 读取输出并累积，防止纯计算被编译器裁剪。反传和能量阶段保持轨迹固定。
    double total = 0.0;
    const auto start = std::chrono::steady_clock::now();
    for (int iteration = 0; iteration < repetitions; ++iteration) {
        if (stage == Stage::Generate || stage == Stage::Combined) {
            const double scale = iteration % 2 == 0 ? 1.0 + perturbation : 1.0;
            data.head(0, 0) = scale * position_m;
            if (change_time) {
                data.times_s(0) = scale * original_s;
            }
            total += runner.generate(data).back().sum();
        }
        if (stage == Stage::Backward || stage == Stage::Combined) {
            runner.backward(data);
            total += runner.times()(0);
        }
        if (stage == Stage::Energy) {
            total += runner.energy();
            total += runner.times()(0);
        }
    }
    const auto elapsed = std::chrono::steady_clock::now() - start;
    checksum = total;
    return std::chrono::duration<double, std::micro>(elapsed).count() / repetitions;
}

/** @brief 交替计时次序后取各自中位数，避免固定顺序的热机偏差。
 * @param data 共用输入。
 * @param label 网格模式。
 * @param change_time 是否每轮更新段时长。
 * @param stage 被测阶段。
 * @param name 阶段的 CSV 标识。
 */
void benchmark(const Fixture &data, const char *label, bool change_time, Stage stage, const char *name) {
    constexpr int target_pieces = 4096;
    constexpr int minimum_calls = 8;
    const int calls = std::max(minimum_calls, target_pieces / int(data.times_s.size()));
    Samples current{};
    Samples block{};
    Samples original{};
    for (int batch = 0; batch < batches; ++batch) {
        if (batch % 2 == 0) {
            current[batch] = measure<Trajectory>(stage, data, change_time, calls);
            block[batch] = measure<Block>(stage, data, change_time, calls);
            original[batch] = measure<Original>(stage, data, change_time, calls);
        } else {
            original[batch] = measure<Original>(stage, data, change_time, calls);
            block[batch] = measure<Block>(stage, data, change_time, calls);
            current[batch] = measure<Trajectory>(stage, data, change_time, calls);
        }
    }

    // 每种实现独立取中位数，保留绝对耗时方便二次分析。
    const auto median = [](Samples &samples) {
        std::sort(samples.begin(), samples.end());
        return samples[batches / 2];
    };
    std::cout << degree << ',' << data.times_s.size() << ',' << label << ',' << name << ','
              << calls << ',' << median(current) << ',' << median(block) << ',' << median(original) << '\n';
}

/** @brief 比较变时长、固定非均匀、等距三种优化循环的单线程耗时。
 * @return 完成所有阶段且结果有限时返回零。
 */
int timing() {
    std::cout << "degree,pieces,mesh,stage,calls,current_us,block_us,original_us\n";
    for (int pieces : {1, 4, 16, 64, 256, 1024}) {
        for (Mesh mesh : {Mesh::Uniform, Mesh::Varied}) {
            const auto data = sample(pieces, mesh, base_seed + pieces);
            const bool changing = mesh == Mesh::Varied;
            const char *label = changing ? "changing" : "uniform";
            benchmark(data, label, changing, Stage::Generate, "generate");
            benchmark(data, label, changing, Stage::Backward, "backward");
            benchmark(data, label, changing, Stage::Energy, "energy");
            benchmark(data, label, changing, Stage::Combined, "combined");
            if (changing) {
                benchmark(data, "fixed", false, Stage::Generate, "generate");
                benchmark(data, "fixed", false, Stage::Combined, "combined");
            }
        }
    }
    return std::isfinite(checksum) ? 0 : 1;
}

}  // namespace checks

/** @brief 默认执行精度回归，显式 --timing 时输出基准 CSV。
 * @param argc 包含程序名的参数个数。
 * @param argv 由进程持有的非空参数数组，仅在 main 内借用。
 * @return 成功返回零，未知参数返回二，数值异常导致测试失败。
 */
int main(int argc, char **argv) {
    std::cout << std::setprecision(10);
    if (argc == 1) {
        return checks::accuracy();
    }
    constexpr int option_index = 1;
    if (argc == option_index + 1 && std::string(argv[option_index]) == "--timing") {
        return checks::timing();
    }
    return 2;
}
