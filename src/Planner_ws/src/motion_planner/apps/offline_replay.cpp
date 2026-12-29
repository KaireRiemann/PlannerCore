#include "config/offline.hpp"
#include "config/replay_options.hpp"
#include "io/offline/forest.hpp"
#include "optimization/geometry/verify.hpp"
#include "optimization/solver/preconditioner.hpp"
#include "optimization/parameterization/guide.hpp"
#include <iomanip>
#include <iostream>

namespace motion_planner::optimization {

/** @brief 回放固定离线请求，标准输出仅包含通过物理复核的归一化升幂系数。
 * @param path 森林轨迹格式文件。
 * @param mode 求解目标模式。
 * @param source guide 沿用输入时长，path 忽略时长并按折线几何重分配。
 * @param metric 本次求解独占的初始逆度量设置。
 * @return 通过离线检查为零，未通过为非零，不提供真实地图或执行许可。
 */
int replay(const std::string &path, Mode mode, const std::string &source, const MetricOptions &metric) {
    if (source != "guide" && source != "path") {
        throw std::invalid_argument("expected guide or path");
    }
    constexpr int degree = BACKEND_DEGREE;
    ExperimentOptions options;
    options.metric = metric;
    auto policy = replayPolicy<degree>();
    policy.mode = mode;
    const auto hard = readForest<degree>(path, policy);
    const auto request = reserveForReplay(hard);
    ExperimentSolver<degree> backend(request, hard, options);
    // 按显式来源决定物理初值。重分配失败时拒绝静默切换输入语义。
    std::optional<Variables> initial;
    if (source == "path") {
        initial = retimePolyline(request, options.minimum_s, options.cruise_fraction);
        if (!initial) {
            throw std::invalid_argument("invalid geometric timing");
        }
    }
    const auto &seed = initial ? *initial : request.guide;
    const auto result = backend.solve(seed);
    if (!result.isValid()) {
        std::cerr << "no certified candidate, stop=" << stopName(result.stop) << std::endl;
        return 2;
    }
    const auto &candidate = result.best->physical;

    // 拒绝使用最后一次试探缓存，只重新评价求解器已接受的点。
    Objective<degree> objective(request);
    Problem<degree>::Curve::Gradient gradient;
    const auto cost = objective.evaluate(candidate, gradient);
    const auto &blocks = objective.curve().normalizedCoefficients();
    const auto check = verify(hard, blocks, candidate.durations_s, options.verification_depth);
    std::cerr << "source=" << source << " initial_s=" << seed.durations_s.sum()
              << " iterations=" << result.iterations << " evaluations=" << result.evaluations
              << " metric_attempts=" << result.metric.attempts << " builds=" << result.metric.builds
              << " fallbacks=" << result.metric.fallbacks
              << " checks=" << result.checks << " used_arc=" << result.used_arc
              << " selected_step=" << result.best->iteration << " original=" << result.best->original
              << " stop=" << stopName(result.stop) << " cost=" << cost.total()
              << " energy_term=" << cost.energy << " time_term=" << cost.time
              << " native_skips=" << cost.native_skips << " subtree_skips=" << cost.subtree_skips
              << " tested_leaves=" << cost.tested_leaves << " active=" << cost.active << '\n';
    if (check != Check::Clear) {
        std::cerr << (check == Check::Violated ? "violated" : "unresolved") << '\n';
        return 2;
    }

    // 单位为米，u 是归一化局部相位，时长单列保留秒数。
    std::cout << std::setprecision(17) << "piece,duration_s,power,x_m,y_m,z_m\n";
    for (Index piece = 0; piece < candidate.durations_s.size(); ++piece) {
        for (int power = 0; power <= degree; ++power) {
            const auto row = blocks[piece].row(power);
            std::cout << piece << ',' << candidate.durations_s(piece) << ',' << power << ','
                      << row.x() << ',' << row.y() << ',' << row.z() << '\n';
        }
    }
    return std::cout ? 0 : 1;
}

}  // namespace motion_planner::optimization

/** @brief 启动单线程离线回放，无 ROS 和外部优化器依赖。
 * @param argc 参数数量，含程序名。
 * @param argv 进程持有的非空命令行，仅读取至调用结束。
 * @return 输出物理复核通过的候选为零，参数、求解或验证失败返回非零。
 */
int main(int argc, char **argv) {
    using namespace motion_planner::optimization;
    enum Argument { Executable, File, Evaluation, Source, Metric, Count };
    if (argc < Source || argc > Count) {
        std::cerr << "usage: " << argv[Executable] << " INPUT dense|full|tree [guide|path [scalar|jump|gram|jump_time|gram_time|coupled|coupled_cached|coupled_quarter]]\n";
        return 1;
    }
    try {
        const auto metric = parseMetric(argc == Count ? argv[Metric] : "scalar");
        const auto source = argc > Source ? argv[Source] : "guide";
        return replay(argv[File], parseMode(argv[Evaluation]), source, metric);
    } catch (const std::exception &error) {
        std::cerr << error.what() << std::endl;
        return 1;
    }
}
