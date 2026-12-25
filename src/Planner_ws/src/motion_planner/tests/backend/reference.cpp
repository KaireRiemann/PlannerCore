#include "reference.hpp"

#include <traj_opt/costfunctional_manager/exp_convex_cost_manager.hpp>
#include <traj_opt/costfunctional_manager/exp_integal_cost_manager.hpp>
#include <traj_opt/costfunctional/spatialmap/identify_spatial_map.hpp>
#include <traj_opt/costfunctional/temporalmap/identity_time_map.hpp>
#include <traj_opt/costfunctional/temporalcosts/linear_time_cost.hpp>
#include <traj_opt/minco/minco_optimizer.hpp>

namespace motion_planner::optimization::comparison {

struct Reference::Impl {
    using Optimizer = minco::MINCOOptimizer<3, (BACKEND_DEGREE + 1) / 2,
        temporal_map::IdentityTimeMap, spatial_map::IdentitySpatialMap<3>>;
    Optimizer optimizer;
    cost_functional::LinearTimeCost time;
    general_utils::PolyhedraH regions;
    Eigen::VectorXi indices;
    flatness::FlatnessMap flat;
    cost_functional_manager::ExpIntegralCostManager dense;
    cost_functional_manager::ExpConvexCostManager hull;
    bool integral = false;
    Decision times_s;

    /** @brief 检查管理器所借用的段绑定。
     * @return 每段独占一个有效区域且时间为正时为真。
     */
    bool isValid() const {
        return times_s.size() == indices.size() && indices.size() == static_cast<Index>(regions.size())
            && times_s.size() > 0 && times_s.minCoeff() > 0.0;
    }

    /** @brief 将世界系单位半空间转为原版每行四列格式。
     * @param problem 冻结的测试请求。
     */
    void bind(const Request &problem) {
        constexpr int plane_columns = Vector::RowsAtCompileTime + 1;
        regions.resize(problem.corridors.size());
        indices.resize(times_s.size());
        for (Index piece = 0; piece < times_s.size(); ++piece) {
            indices(piece) = static_cast<int>(piece);
            const auto &faces = problem.corridors[piece];
            auto &region = regions[piece];
            region.resize(faces.size(), plane_columns);
            for (Index row = 0; row < region.rows(); ++row) {
                region.row(row) << faces[row].normal.transpose(), faces[row].offset_m;
            }
        }
    }

    /** @brief 配置原版两条基线，关闭平坦性、参考引导及集群项。
     * @param policy 共同限值与罚权，使用原版单位尺度。
     */
    void configure(const Policy &policy) {
        constexpr int bounds_count = 6;
        constexpr int weights_count = 7;
        general_utils::VecDf limits(bounds_count);
        general_utils::VecDf weights(weights_count);
        const auto &penalty = policy.weights.penalty;
        limits << policy.speed_m_s, policy.acceleration_m_s2, policy.jerk_m_s3, 50.0, 0.1, 100.0;
        weights << penalty[Position], penalty[Velocity], penalty[Acceleration], penalty[Jerk], 0.0, 0.0, 0.0;
        flat.reset(1.0, 9.81, 0.0, 0.0, 0.0, 1e-4);
        integral = policy.mode == Mode::Dense;
        hull.configure(traj_opt::convex_hull::Basis::Bezier, policy.depth, policy.position_scale_m);
        dense.reset(&regions, &indices, nullptr, nullptr, policy.smoothing, limits, weights, &flat, {}, {}, 0.0);
        hull.reset(&regions, &indices, nullptr, nullptr, policy.smoothing, limits, weights, &flat, {}, {}, 0.0);
        time.weight = policy.weights.time;
        optimizer.setEnergyWeight(policy.weights.energy);
        optimizer.setSamplesPerPiece(policy.intervals);
    }
};

Reference::Reference(const Request &problem) : data_(std::make_unique<Impl>()) {
    auto &state = *data_;
    state.times_s = problem.guide.durations_s;
    state.bind(problem);
    state.configure(problem.policy);

    // MINCO 接口要求路点矩阵显式包含首尾位置。
    const Index pieces = state.times_s.size();
    Points points(pieces + 1, int(Vector::RowsAtCompileTime));
    points.row(0) = problem.head.col(Position).transpose();
    points.middleRows(1, pieces - 1) = problem.guide.points_m;
    points.row(pieces) = problem.tail.col(Position).transpose();
    const std::vector<double> times(state.times_s.data(), state.times_s.data() + pieces);
    if (!state.isValid() || !state.optimizer.setInitState(times, points, problem.head, problem.tail)) {
        throw std::runtime_error("real_planner initialization failed");
    }
}

Reference::~Reference() = default;

double Reference::evaluate(const Decision &physical, Decision &gradient) {
    auto &state = *data_;
    state.times_s = physical.head(state.indices.size());
    gradient.resize(physical.size());
    if (state.integral) {
        return state.optimizer.evaluate(physical, gradient, state.time, state.dense);
    }
    return state.optimizer.evaluate(physical, gradient, state.time, state.hull);
}

Decision Reference::penaltyLog() const {
    constexpr int penalty_count = 7;
    constexpr int first_penalty = 1;
    constexpr int energy_slot = 0;
    Decision log(penalty_count + first_penalty);
    log(energy_slot) = data_->optimizer.lastEnergyCost();
    const auto &manager_log = data_->integral ? data_->dense.getPenaltyLog() : data_->hull.getPenaltyLog();
    log.tail(penalty_count) = manager_log.segment(first_penalty, penalty_count);
    return log;
}

Blocks Reference::coefficients() const {
    const auto &source = data_->optimizer.getTrajectory().getCoefficients();
    constexpr int order = BACKEND_DEGREE + 1;
    Blocks blocks(data_->times_s.size());
    for (Index piece = 0; piece < data_->times_s.size(); ++piece) {
        double scale = 1.0;
        for (int power = 0; power < order; ++power) {
            blocks[piece].row(power) = scale * source.row(piece * order + power);
            scale *= data_->times_s(piece);
        }
    }
    return blocks;
}

}  // namespace motion_planner::optimization::comparison
