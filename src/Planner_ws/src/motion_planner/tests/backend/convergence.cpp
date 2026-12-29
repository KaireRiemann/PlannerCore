#include "native_solver.hpp"
#include "config/replay_options.hpp"
#include "optimization/parameterization/guide.hpp"
#include "optimization/solver/preconditioner.hpp"
#include <iomanip>
#include <iostream>

namespace motion_planner::optimization::comparison {

/** @brief 恢复旧版坐标、时间初值、有限记忆和单向回溯。
 * @param soft 共同软余量请求。
 * @param hard 不收紧的物理硬限。
 * @param goal 可选的首次质量达标停止条件。
 * @param baseline 原版求解参数与当前预算。
 * @return 已接受点及实际工作量，拒绝点不参与统计达标。
 */
Outcome previous(const Request &soft, const Request &hard, const std::optional<QualityGoal> &goal,
                 const Budget &baseline) {
    Coordinates coordinates(soft.guide, minimum_s, scale_m);
    Backend<degree> backend(soft, minimum_s, scale_m);
    const auto evaluate = [&](const Decision &point, Decision &gradient) {
        return backend.evaluate(point, gradient);
    };
    const auto accepted = [&](const Solution &step) -> std::optional<Stop> {
        const auto &curve = backend.lastTrial();
        if (goal && step.cost <= goal->max_cost && curve.durations().sum() <= goal->max_duration_s
            && matches(hard, curve.normalizedCoefficients(), curve.durations(), step.cost, *goal)) {
            return Stop::Target;
        }
        return std::nullopt;
    };
    const auto initial = coordinates.encode(soft.guide);
    const auto solution = minimize(coordinates, initial, baseline, evaluate, accepted);
    return {backend.recover(solution).value(), solution.cost, solution.iterations,
            solution.evaluations, stopName(solution.stop)};
}

enum class Method {
    Previous, Fast, Dense, Kernel, Phase, Preserve, UnitSpace, UnitTime, Armijo, NoStretch, WideRange,
    Guided, Path, GuidedArmijo, Jump, Gram, JumpTime, GramTime, Coupled, Cached, Partial
};

struct Trial {
    Method method;
    std::string name;
    bool targeted = false;
    bool strict = false;
    std::vector<double> samples_us{};
    Outcome last{};

    /** @brief 检查计时结果。
     * @return 结果完整且记录了实际运行耗时时为真。
     */
    bool isValid() const {
        return !name.empty() && !samples_us.empty() && last.isValid() && (!strict || targeted);
    }
};

/** @brief 单独关闭某项设计，以相同硬限和质量门槛进行消融。
 * @param method 方法标识。
 * @param goal 显式要求，空时由物理稳定性判据停止。
 * @return 一次独立求解的选项。
 */
ExperimentOptions configure(Method method, const std::optional<QualityGoal> &goal) {
    ExperimentOptions options;
    options.goal = goal;
    if (method == Method::Coupled || method == Method::Cached || method == Method::Partial) {
        const auto full = method == Method::Coupled ? "coupled" : "coupled_cached";
        options.metric = parseMetric(method == Method::Partial ? "coupled_quarter" : full);
        return options;
    }
    if (method == Method::Jump || method == Method::Gram || method == Method::JumpTime || method == Method::GramTime) {
        const bool time = method == Method::JumpTime || method == Method::GramTime;
        const bool jump = method == Method::Jump || method == Method::JumpTime;
        options.metric.mode = time ? MetricMode::SpatialAndTime : MetricMode::Spatial;
        options.metric.form = jump ? trajectory::EnergyForm::Jump : trajectory::EnergyForm::Gram;
        return options;
    }
    if (method == Method::Guided || method == Method::Path || method == Method::GuidedArmijo) {
        if (method == Method::GuidedArmijo) {
            options.budget.search = Search::Armijo;
        }
        return options;
    }

    // 固定首次阶段报告的设置，独立记录后续变更的引导时间与自适应尺度。
    options.timing = Timing::ArcIfShorter;
    options.scales.fixed_exterior_m = scale_m;
    if (method == Method::Preserve) {
        options.timing = Timing::Preserve;
    }
    if (method == Method::UnitSpace) {
        options.scales.min_length_m = scale_m;
        options.scales.max_length_m = scale_m;
    }
    if (method == Method::WideRange) {
        constexpr double lower_m = 0.05;
        constexpr double upper_m = 0.5;
        options.scales.min_length_m = lower_m;
        options.scales.max_length_m = upper_m;
    }
    if (method == Method::UnitTime) {
        options.scales.time_exponent = 0.0;
    }
    if (method == Method::Armijo) {
        options.budget.search = Search::Armijo;
    }
    options.allow_stretch = method != Method::NoStretch;
    return options;
}

/** @brief 执行一次冷启动，包含初始化、梯度、线搜索和内部复核。
 * @param soft 冻结软目标。
 * @param hard 原始硬约束。
 * @param trial 本轮方法及停止协议。
 * @param limit 由原版固定预算结果计算的质量上限。
 * @param budget 本组原版预算，新版沿用相同迭代与评价上限。
 * @return 求解实际返回的物理候选与状态，没有候选则令回归失败。
 */
Outcome solve(const Request &soft, const Request &hard, const Trial &trial, const QualityGoal &limit,
              const Budget &budget) {
    const std::optional<QualityGoal> goal = trial.targeted ? std::make_optional(limit) : std::nullopt;
    if (trial.method == Method::Previous) {
        return previous(soft, hard, goal, budget);
    }
    if (trial.method == Method::Fast || trial.method == Method::Kernel || trial.method == Method::Dense) {
        auto request = soft;
        if (trial.method == Method::Dense) {
            request.policy.mode = Mode::Dense;
        }
        return NativeRun(request, hard, goal).run(trial.method == Method::Kernel, budget.iterations);
    }

    // 只有通过连续复核的候选才允许进入对比。
    auto options = configure(trial.method, goal);
    options.budget.iterations = budget.iterations;
    options.budget.evaluations = budget.evaluations;
    ExperimentSolver<degree> solver(soft, hard, options);
    const auto result = trial.method == Method::Path
        ? solver.solve(retimePolyline(soft, options.minimum_s, options.cruise_fraction).value()) : solver.solve();
    if (!result.isValid()) {
        throw std::runtime_error(trial.name + " no verified solution");
    }
    return {result.best->physical, result.best->terms.total(), result.iterations, result.evaluations,
            stopName(result.stop), result.stretched, result.used_arc, std::nullopt, result.metric};
}

/** @brief 在计时之外，按各自的真实多项式重算连续验证与峰值。
 * @param hard 未收紧的物理请求。
 * @param trial 算法及实际返回点。
 * @param curve 共同凸包目标重建的 NUBS 曲线。
 * @return 使用各自导出系数计算的独立实测指标。
 */
Quality audit(const Request &hard, const Trial &trial, const Curve &curve) {
    const auto &values = trial.last.physical;
    if (trial.method == Method::Fast || trial.method == Method::Dense || trial.method == Method::Kernel) {
        Reference reference(reserveForReplay(hard));
        Decision point;
        Decision gradient;
        pack(values.durations_s, values.points_m, point);
        reference.evaluate(point, gradient);
        return measure(hard, reference.coefficients(), values.durations_s);
    }
    return measure(hard, curve.normalizedCoefficients(), values.durations_s);
}

/** @brief 打印统一目标复评和求解计时，未达标行照实保留。
 * @param label 固定场景名。
 * @param trial 多轮计时和最后一次返回的物理变量。
 * @param hard 原始物理约束。
 * @param goal 独立质量上限。
 * @return 物理指标有限，且任何声明达标的结果均通过独立检查时为真。
 */
bool report(const std::string &label, const Trial &trial, const Request &hard, const QualityGoal &goal) {
    Objective<degree> judge(reserveForReplay(hard));
    Curve::Gradient gradient;
    const auto &out = trial.last;
    const auto time_s = out.physical.durations_s.sum();
    const double cost = judge.evaluate(out.physical, gradient).total();
    const auto quality = audit(hard, trial, judge.curve());
    const bool qualified = goal.reached(cost, time_s, quality.energy) && quality.check == Check::Clear;
    const char *check = "unresolved";
    if (quality.check == Check::Clear) {
        check = "clear";
    } else if (quality.check == Check::Violated) {
        check = "violated";
    }

    // 离散最近秩分位数。独立复评和输出均在计时外。
    auto samples = trial.samples_us;
    std::sort(samples.begin(), samples.end());
    const auto quantile = [&](double fraction) {
        return samples.at(static_cast<std::size_t>(std::ceil(fraction * samples.size())) - 1);
    };
    const char *protocol = trial.targeted ? "goal" : "natural";
    if (trial.strict) {
        protocol = "strict";
    }
    std::cout << degree << ',' << label << ',' << out.physical.durations_s.size() << ',' << trial.name
              << ',' << protocol << ',' << out.steps << ',' << out.calls
              << ',' << out.reason << ',' << samples.size() << ',' << quantile(0.50) << ',' << quantile(0.95)
              << ',' << out.cost << ',' << cost << ',' << time_s << ',' << quality.length_m << ',' << quality.energy
              << ',' << quality.max_plane_m << ',' << quality.peaks[Velocity] << ',' << quality.peaks[Acceleration]
              << ',' << quality.peaks[Jerk] << ',' << check << ',' << goal.max_cost << ',' << goal.max_duration_s
              << ',' << goal.max_energy << ',' << qualified << ',' << out.used_arc << ',' << out.stretched
              << ',' << out.metric.attempts << ',' << out.metric.builds << ',' << out.metric.fallbacks << '\n';
    const bool claimed = out.reason == "target" || out.reason == "observed";
    return trial.isValid() && quality.isValid() && std::isfinite(cost) && (!claimed || qualified)
        && ((trial.method != Method::Phase && trial.method != Method::Guided && trial.method != Method::Path)
            || quality.check == Check::Clear);
}

enum class Suite { Standard, Extended, Guide, Metric, Joint };

/** @brief 针对同一物理初值生成自然终止、工程门槛和严格等质量三组对照。
 * @param suite 度量或时空耦合实验，后者保留相同的空间 Jump 与原生参照。
 * @return 包括实际上游求解器及结构化度量的独立计时记录。
 */
std::vector<Trial> metricTrials(Suite suite) {
    std::vector<Trial> trials{{Method::Dense, "real_dense"}};
    std::vector<Trial> methods{{Method::Guided, "scalar"}, {Method::Fast, "real_fast"},
                               {Method::Kernel, "real_kernel"}, {Method::Jump, "jump"}};
    if (suite == Suite::Joint) {
        methods.insert(methods.end(), {{Method::Coupled, "coupled"}, {Method::Cached, "coupled_cached"},
                                      {Method::Partial, "coupled_quarter"}});
    } else {
        methods.insert(methods.end(), {{Method::Gram, "gram"}, {Method::JumpTime, "jump_time"},
                                      {Method::GramTime, "gram_time"}});
    }
    for (const auto &base : methods) {
        if (base.method != Method::Kernel) {
            trials.push_back(base);
        }
        trials.push_back({base.method, base.name, true});
        trials.push_back({base.method, base.name, true, true});
    }
    return trials;
}

/** @brief 固定基线质量后轮换各方法的执行顺序，预热轮不计时。
 * @param label 场景标识。
 * @param hard 固定的场景请求。
 * @param rounds 正计时轮数。
 * @param suite 固定测试组，度量组以未预条件的当前版本作基准。
 * @return 原基线可行且所有达标声明真实时为真。
 */
bool benchmark(const std::string &label, const Request &hard, int rounds, Suite suite) {
    const bool extended = suite == Suite::Extended;
    constexpr double cost_ratio = 1.05;
    constexpr double time_ratio = 1.05;
    constexpr double energy_ratio = 1.10;
    const Request soft = reserveForReplay(hard);
    Budget budget = Budget::baseline();
    if (extended) {
        constexpr int extended_iterations = 2000;
        constexpr int extended_evaluations = 6000;
        budget.iterations = extended_iterations;
        budget.evaluations = extended_evaluations;
    }
    const bool matched = suite == Suite::Metric || suite == Suite::Joint;
    const auto baseline = matched
        ? solve(soft, hard, {Method::Guided, "scalar"}, {}, budget)
        : previous(soft, hard, std::nullopt, budget);
    Objective<degree> judge(soft);
    Curve::Gradient gradient;
    const double cost = judge.evaluate(baseline.physical, gradient).total();
    const auto &times_s = baseline.physical.durations_s;
    const auto quality = measure(hard, judge.curve().normalizedCoefficients(), times_s);
    const QualityGoal goal{cost_ratio * cost, time_ratio * times_s.sum(), energy_ratio * quality.energy};
    // 严格协议只为两种解析积分的浮点舍入留出余量。
    constexpr double rounding = 1.0 + 1e-9;
    const QualityGoal strict{rounding * cost, rounding * times_s.sum(), rounding * quality.energy};
    if (!goal.isValid() || quality.check != Check::Clear) {
        throw std::runtime_error(label + " invalid reference");
    }
    std::vector<Trial> trials{
        {Method::Previous, "previous"}, {Method::Fast, "real_fast"}, {Method::Dense, "real_dense"},
        {Method::Phase, "phase1"}, {Method::Previous, "previous", true}, {Method::Kernel, "real_kernel", true},
        {Method::Fast, "real_fast", true}, {Method::Phase, "phase1", true},
        {Method::WideRange, "wide_range", true},
        {Method::Previous, "previous", true, true}, {Method::Fast, "real_fast", true, true},
        {Method::Kernel, "real_kernel", true, true}, {Method::Phase, "phase1", true, true}
    };
    if (!extended) {
        trials.insert(trials.end(), {
            {Method::Preserve, "preserve", true}, {Method::UnitSpace, "unit_space", true},
            {Method::UnitTime, "unit_time", true}, {Method::Armijo, "armijo", true},
            {Method::NoStretch, "no_stretch", true}
        });
    }

    if (suite == Suite::Guide) {
        trials = {
            {Method::Guided, "guided"}, {Method::Path, "path"}, {Method::Phase, "phase1"},
            {Method::GuidedArmijo, "guided_armijo"}, {Method::Preserve, "fixed_exterior"},
            {Method::Previous, "previous", true}, {Method::Fast, "real_fast", true},
            {Method::Guided, "guided", true}, {Method::Path, "path", true}, {Method::Phase, "phase1", true},
            {Method::GuidedArmijo, "guided_armijo", true}, {Method::Preserve, "fixed_exterior", true},
            {Method::Guided, "guided", true, true}, {Method::Path, "path", true, true}
        };
    }

    if (matched) {
        trials = metricTrials(suite);
    }

    // 单独热身，轮换首个执行方法以降低处理器频率漂移的影响。
    for (int round = 0; round <= rounds; ++round) {
        for (auto &trial : trials) {
            const auto start = Timer::now();
            const auto outcome = solve(soft, hard, trial, trial.strict ? strict : goal, budget);
            const auto end = outcome.observed_at.value_or(Timer::now());
            if (round > 0) {
                trial.samples_us.push_back(std::chrono::duration<double, std::micro>(end - start).count());
            }
            trial.last = outcome;
        }
        std::rotate(trials.begin(), trials.begin() + 1, trials.end());
    }
    bool passed = true;
    for (const auto &trial : trials) {
        passed = report(label, trial, hard, trial.strict ? strict : goal) && passed;
    }
    return passed;
}

}  // namespace motion_planner::optimization::comparison

/** @brief 运行固定样本的求解器回归或多轮计时。
 * @param argc 参数数量，含程序名。
 * @param argv 进程借用的非空参数表，调用期间有效。
 * @return 数值正确时返回零，参数错误或回归失败时返回非零。
 */
int main(int argc, char **argv) {
    using namespace motion_planner::optimization;
    using namespace motion_planner::optimization::comparison;
    enum Argument { Program, Flag, Count };
    constexpr int timed_rounds = 21;
    if (argc > Count) {
        return 2;
    }
    Suite suite = Suite::Standard;
    const std::string flag = argc == Count ? argv[Flag] : "--benchmark";
    if (flag == "--extended") {
        suite = Suite::Extended;
    } else if (flag == "--guide") {
        suite = Suite::Guide;
    } else if (flag == "--metric" || flag == "--metric-check") {
        suite = Suite::Metric;
    } else if (flag == "--coupled" || flag == "--coupled-check") {
        suite = Suite::Joint;
    } else if (flag != "--benchmark") {
        return 2;
    }
    const int rounds = argc == Count && flag != "--metric-check" && flag != "--coupled-check" ? timed_rounds : 1;
    std::cout << std::setprecision(12)
              << "degree,case,pieces,method,protocol,iterations,evaluations,stop,rounds,p50_us,p95_us,"
                 "solver_cost,cost,time_s,length_m,energy,max_plane_m,speed_m_s,acc_m_s2,jerk_m_s3,check,"
                 "cost_limit,time_limit_s,energy_limit,qualified,used_arc,stretched,attempts,builds,fallbacks\n";
    try {
        if (suite == Suite::Extended) {
            const auto forest = readForest<degree>(FOREST_FILE, replayPolicy<degree>());
            return benchmark("extended_forest", forest, rounds, suite) ? 0 : 1;
        }
        const auto compare = [&](const std::string &label, const Request &problem) {
            const bool passed = benchmark(label, problem, rounds, suite);
            if (suite != Suite::Metric && suite != Suite::Joint) {
                return passed;
            }
            // 从几何路径独立分配一次，各方法共用完全相同的物理初值，计时不含路径转换。
            auto geometric = problem;
            const ExperimentOptions defaults;
            geometric.guide = retimePolyline(reserveForReplay(problem), defaults.minimum_s,
                                             defaults.cruise_fraction).value();
            return benchmark("path_" + label, geometric, rounds, suite) && passed;
        };
        bool pass = compare("single", zigzag(1, 0.0));
        pass = compare("gate", zigzag(4, 0.5)) && pass;
        pass = compare("turns", zigzag(16, 0.65)) && pass;
        pass = compare("smooth", zigzag(32, 0.04)) && pass;
        pass = compare("forest", readForest<degree>(FOREST_FILE, replayPolicy<degree>())) && pass;
        return pass ? 0 : 1;
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
