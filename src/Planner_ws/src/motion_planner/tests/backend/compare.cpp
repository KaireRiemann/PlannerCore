#include "quality.hpp"
#include "reference.hpp"
#include <iomanip>
#include <iostream>

namespace motion_planner::optimization::comparison {

constexpr int repetitions = 21;
constexpr int probes = 5;
constexpr double tolerance = 1e-6;
constexpr double directional_tolerance = 2e-5;

/** @brief 输出求解退出原因。
 * @param status 实际的求解状态。
 * @return CSV 中的状态名，静态生命周期。
 */
const char *statusName(Stop status) {
    switch (status) {
        case Stop::Gradient: return "gradient";
        case Stop::Relative: return "relative";
        case Stop::Iterations: return "iterations";
        case Stop::Evaluations: return "evaluations";
        case Stop::Deadline: return "deadline";
        case Stop::LineSearch: return "line_search";
        default: return "invalid";
    }
}

/** @brief 统计离散最近秩分位数。
 * @param samples 已完成预热的各次微秒数副本。
 * @param fraction 分位值，范围 (0,1]。
 * @return 对应微秒数。
 */
double quantile(std::vector<double> samples, double fraction) {
    std::sort(samples.begin(), samples.end());
    return samples.at(static_cast<std::size_t>(std::ceil(samples.size() * fraction)) - 1);
}

struct Accuracy {
    double cost = 0.0;
    double coefficient = 0.0;
    double points = 0.0;
    double durations = 0.0;
    double direction = 0.0;

    /** @brief 检查同目标物理梯度、一阶方向导数及系数的误差门槛。
     * @return 所有误差均在约定范围内时为真。
     */
    bool isValid() const {
        return cost < tolerance && coefficient < tolerance && points < tolerance
            && durations < tolerance && direction < directional_tolerance;
    }
};

/** @brief 计算带单位底限的最大范数相对误差。
 * @param actual 当前物理向量。
 * @param reference 原版物理向量。
 * @return 零维内点块返回零，非有限输入抛异常。
 */
template<typename Matrix>
double scaled(const Matrix &actual, const Matrix &reference) {
    if (!actual.allFinite() || !reference.allFinite()) {
        throw std::runtime_error("non-finite comparison");
    }
    if (actual.size() == 0) {
        return 0.0;
    }
    return (actual - reference).cwiseAbs().maxCoeff() / std::max(1.0, reference.cwiseAbs().maxCoeff());
}

/** 每个方法独占曲线、管理器与计算缓存，原版仅在测试中链接。 */
class Method {
    std::unique_ptr<Reference> upstream_;
    std::unique_ptr<Backend<degree>> backend_;
    std::vector<double> evaluations_us_;
    std::vector<double> solves_us_;
    Solution last_;
    Accuracy accuracy_;
    std::string name_;

public:
    /** @brief 固定同一请求的计算方式。
     * @param name CSV 中的方法标识。
     * @param problem 冻结的输入请求副本。
     * @param mode 原版及 NUBS 的对应目标类型。
     * @param upstream 是否直接运行原版实现。
     */
    Method(std::string name, Request problem, Mode mode, bool upstream) : name_(std::move(name)) {
        problem.policy.mode = mode;
        if (upstream) {
            upstream_ = std::make_unique<Reference>(problem);
        } else {
            backend_ = std::make_unique<Backend<degree>>(problem, minimum_s, scale_m);
        }
    }

    /** @brief 以共同物理坐标求值。
     * @param physical 物理秒数和逐点 xyz。
     * @param[out] gradient 同序物理梯度。
     * @return 实际代价和，非有限结果拒绝计入数据。
     */
    double evaluate(const Decision &physical, Decision &gradient) {
        const double value = upstream_ ? upstream_->evaluate(physical, gradient)
                                       : backend_->evaluate(physical, gradient);
        if (!std::isfinite(value) || !gradient.allFinite()) {
            throw std::runtime_error("invalid objective");
        }
        return value;
    }

    /** @brief 导出最近一次物理评价结果。
     * @return 各段归一化系数副本。
     */
    Blocks coefficients() const {
        return upstream_ ? upstream_->coefficients() : backend_->lastTrial().normalizedCoefficients();
    }

    /** @brief 在一组共同物理点上核对原版和独立中心差分。
     * @param[in,out] baseline 同目标原版，原版自身仅检查方向导数。
     * @param seed 初始物理秒数与逐点 xyz。
     * @param pieces 正段数。
     */
    void compare(Method &baseline, const Decision &seed, Index pieces) {
        constexpr double amplitude = 0.003;
        constexpr double step = 1e-6;
        const Index spatial = seed.size() - pieces;
        Decision gradient;
        Decision expected;
        Decision scratch;
        for (int probe = 0; probe < probes; ++probe) {
            const Decision indices = Decision::LinSpaced(seed.size(), 1.0, double(seed.size()));
            const Decision delta = (indices * probe).array().sin();
            const Decision point = seed + amplitude * delta;
            const double value = evaluate(point, gradient);
            const auto blocks = coefficients();
            const double target = baseline.evaluate(point, expected);
            const auto reference = baseline.coefficients();
            const double error = std::abs(value - target) / std::max(1.0, std::abs(target));
            accuracy_.cost = std::max(accuracy_.cost, error);
            const double space = scaled(gradient.tail(spatial), expected.tail(spatial));
            const double time = scaled(gradient.head(pieces), expected.head(pieces));
            accuracy_.points = std::max(accuracy_.points, space);
            accuracy_.durations = std::max(accuracy_.durations, time);
            for (Index piece = 0; piece < pieces; ++piece) {
                const double difference = scaled(blocks[piece], reference[piece]);
                accuracy_.coefficient = std::max(accuracy_.coefficient, difference);
            }

            // 各实现直接在自身代价上做方向差分，不把跨算法一致性当作解析正确性。
            const Decision direction = (indices * (probe + 1)).array().cos().matrix().normalized();
            const double upper = evaluate(point + step * direction, scratch);
            const double lower = evaluate(point - step * direction, scratch);
            const double numeric = (upper - lower) / (2.0 * step);
            const double residual = std::abs(numeric - gradient.dot(direction));
            const double scale = std::max(1.0, gradient.lpNorm<Eigen::Infinity>());
            accuracy_.direction = std::max(accuracy_.direction, residual / scale);
        }
    }

    /** @brief 分别测量改变网格的完整求值与从相同起点的联合求解。
     * @param problem 物理参考问题。
     * @param record 预热时为假。
     * @param budget 各方法相同的迭代上限。
     */
    void time(const Request &problem, bool record, const Budget &budget) {
        constexpr int batch = 32;
        constexpr double variation = 0.002;
        using Microseconds = std::chrono::duration<double, std::micro>;
        const Coordinates coordinates(problem.guide, minimum_s, scale_m);
        const Decision initial = coordinates.encode(problem.guide);
        const auto objective = [this](const Decision &physical, Decision &gradient) {
            return evaluate(physical, gradient);
        };

        // 交替扰动各维，防止相同时长缓存使基准过于乐观。
        std::vector<Decision> states(batch);
        Decision diagonal;
        Decision gradient;
        for (int index = 0; index < batch; ++index) {
            const Decision pattern = Decision::LinSpaced(initial.size(), 1.0, double(initial.size()));
            const Decision decision = initial + variation * (pattern * index).array().sin().matrix();
            if (!coordinates.decode(decision, states[index], diagonal)) {
                throw std::runtime_error("invalid timing input");
            }
        }
        const auto start = Timer::now();
        for (const auto &state : states) {
            evaluate(state, gradient);
        }
        const auto middle = Timer::now();
        last_ = minimize(coordinates, initial, budget, objective);
        const auto end = Timer::now();
        if (!last_.isValid()) {
            throw std::runtime_error("no accepted iterate");
        }
        if (record) {
            evaluations_us_.push_back(Microseconds(middle - start).count() / batch);
            solves_us_.push_back(Microseconds(end - middle).count());
        }
    }

    /** @brief 对最终接受点重新求值，独立复核并输出一行 CSV。
     * @param label 场景名。
     * @param problem 原始冻结问题。
     * @return 精度和复算有效时为真，软约束失败单独报告。
     */
    bool report(const std::string &label, const Request &problem) {
        Decision physical;
        Decision diagonal;
        Decision gradient;
        const Coordinates coordinates(problem.guide, minimum_s, scale_m);
        if (!coordinates.decode(last_.decision, physical, diagonal)) {
            throw std::runtime_error("invalid final decision");
        }
        const Index pieces = problem.guide.durations_s.size();
        const double cost = evaluate(physical, gradient);
        const Decision times_s = physical.head(pieces);
        const Quality quality = measure(problem, coefficients(), times_s);
        std::string check = "unresolved";
        if (quality.check == Check::Clear) {
            check = "clear";
        } else if (quality.check == Check::Violated) {
            check = "violated";
        }
        std::cout << degree << ',' << label << ',' << pieces << ',' << name_ << ','
                  << accuracy_.coefficient << ',' << accuracy_.cost << ',' << accuracy_.points << ','
                  << accuracy_.durations << ',' << accuracy_.direction << ','
                  << quantile(evaluations_us_, 0.50) << ',' << quantile(evaluations_us_, 0.95) << ','
                  << quantile(solves_us_, 0.50) << ',' << quantile(solves_us_, 0.95) << ','
                  << last_.iterations << ',' << last_.evaluations << ',' << statusName(last_.stop) << ','
                  << cost << ',' << times_s.sum() << ',' << quality.length_m << ',' << quality.energy << ','
                  << quality.max_plane_m << ',' << quality.peaks[Velocity] << ',' << quality.peaks[Acceleration]
                  << ',' << quality.peaks[Jerk] << ',' << check << std::endl;
        return accuracy_.isValid() && quality.isValid();
    }
};

/** @brief 对同一请求交错轮换五种方法的计时顺序。
 * @param label 场景名。
 * @param hard 原始硬限值。
 * @param reserve 是否在优化中统一预留位置和运动学余量。
 * @param budget 统一求解预算，扩展回放只改变计数上限。
 * @return 所有目标、梯度、系数核对均通过时为真。
 */
bool run(const std::string &label, const Request &hard, bool reserve, const Budget &budget = Budget::baseline()) {
    // 两组实验共用同一个硬验证器。预留量只改变各方法实际使用的软目标。
    const Request problem = reserve ? reserveForReplay(hard) : hard;
    Method dense("real_dense", problem, Mode::Dense, true);
    Method hull("real_hull", problem, Mode::FullHull, true);
    Method sampled("nubs_dense", problem, Mode::Dense, false);
    Method full("nubs_full", problem, Mode::FullHull, false);
    Method fast("nubs_tree", problem, Mode::Hierarchical, false);
    Decision physical;
    pack(problem.guide.durations_s, problem.guide.points_m, physical);
    const Index pieces = problem.guide.durations_s.size();
    dense.compare(dense, physical, pieces);
    hull.compare(hull, physical, pieces);
    sampled.compare(dense, physical, pieces);
    full.compare(hull, physical, pieces);
    fast.compare(hull, physical, pieces);

    // 预热一次，之后每轮改变首个被测方法。
    std::vector<std::reference_wrapper<Method>> methods{dense, hull, sampled, full, fast};
    for (int round = 0; round <= repetitions; ++round) {
        for (Method &method : methods) {
            method.time(problem, round > 0, budget);
        }
        std::rotate(methods.begin(), methods.begin() + 1, methods.end());
    }
    bool pass = true;
    for (Method &method : methods) {
        pass = method.report(label, hard) && pass;
    }
    return pass;
}

}  // namespace motion_planner::optimization::comparison

/** @brief 运行可选的原版双基准，标准输出为可归档 CSV。
 * @param argc 含程序名的参数数目。
 * @param argv 进程持有的非空命令行指针，调用期间只读。
 * @return 精度、梯度和数据有效性检查全部通过为零，否则非零。
 */
int main(int argc, char **argv) {
    using namespace motion_planner::optimization;
    using namespace motion_planner::optimization::comparison;
    std::cout << std::setprecision(12)
              << "degree,case,pieces,method,coeff_error,cost_error,points_error,time_error,fd_error,"
                 "eval_p50_us,eval_p95_us,solve_p50_us,solve_p95_us,iterations,evaluations,stop,"
                 "cost,time_s,length_m,energy,max_plane_m,speed_m_s,acc_m_s2,jerk_m_s3,check\n";
    try {
        enum Argument { Executable, Option, Count };
        if (argc == Count && std::string(argv[Option]) == "--extended") {
            Budget extended = Budget::baseline();
            extended.iterations = 2000;
            extended.evaluations = 6000;
            const auto request = readForest<degree>(FOREST_FILE, replayPolicy<degree>());
            return run("extended_reserve_forest", request, true, extended) ? 0 : 1;
        }
        if (argc != Option) {
            throw std::invalid_argument("expected no options or --extended");
        }
        bool pass = true;
        for (bool reserve : {false, true}) {
            const std::string prefix = reserve ? "reserve_" : "";
            pass = run(prefix + "single", zigzag(1, 0.0), reserve) && pass;
            pass = run(prefix + "gate", zigzag(4, 0.5), reserve) && pass;
            pass = run(prefix + "turns", zigzag(16, 0.65), reserve) && pass;
            pass = run(prefix + "smooth", zigzag(32, 0.04), reserve) && pass;
            pass = run(prefix + "forest", readForest<degree>(FOREST_FILE, replayPolicy<degree>()), reserve) && pass;
        }
        return pass ? 0 : 1;
    } catch (const std::exception &error) {
        std::cerr << error.what() << std::endl;
        return 1;
    }
}
