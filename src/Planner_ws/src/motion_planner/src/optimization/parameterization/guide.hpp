#pragma once

#include "optimization/parameterization/initialization.hpp"
#include <optional>

namespace motion_planner::optimization {

/** 前端世界系路径。每个走廊结点绑定一行采样点，允许段内存在额外弯折。 */
struct GuidePath {
    Points samples_m;
    std::vector<Index> knots;
    std::optional<Eigen::VectorXd> stamps_s;

    /** @brief 校验顺序绑定和可选同一时钟下的秒级时间戳。
     * @return 结点覆盖首尾，采样及时间有限且严格递增时为真。
     */
    bool isValid() const {
        if (samples_m.rows() < 2 || !samples_m.allFinite() || knots.size() < 2
            || knots.front() != 0 || knots.back() != samples_m.rows() - 1
            || std::adjacent_find(knots.begin(), knots.end(), std::greater_equal<Index>()) != knots.end()) {
            return false;
        }
        if (!stamps_s) {
            return true;
        }
        if (stamps_s->size() != samples_m.rows() || !stamps_s->allFinite()) {
            return false;
        }
        for (Index row = 1; row < samples_m.rows(); ++row) {
            if ((*stamps_s)(row) <= (*stamps_s)(row - 1)) {
                return false;
            }
        }
        return true;
    }
};

namespace detail {

/** @brief 根据转角及双向加速可达性建立离散速度包络。
 * @param directions 各边的世界系单位切向量。
 * @param lengths_m 严格正的路径边长（米）。
 * @param request 仅使用端速和物理限值，允许尚无引导时长。
 * @param cruise_m_s 正的巡航速度上限。
 * @return 每个采样点的速度估计，端速无法在局部包络中实现时返回空。
 */
template<int Degree>
std::optional<Eigen::VectorXd> speedEnvelope(const Points &directions, const Eigen::VectorXd &lengths_m,
                                           const Problem<Degree> &request, double cruise_m_s) {
    const Index edges = lengths_m.size();
    const double acceleration = request.policy.acceleration_m_s2;
    Eigen::VectorXd speed = Eigen::VectorXd::Constant(edges + 1, cruise_m_s);
    const double start = directions.row(0).dot(request.head.col(Velocity));
    const double finish = directions.row(edges - 1).dot(request.tail.col(Velocity));
    if (start < 0.0 || finish < 0.0 || start > cruise_m_s || finish > cruise_m_s) {
        return std::nullopt;
    }
    speed(0) = start;
    speed(edges) = finish;

    // 用离散曲率估计侧向加速度上界。原地折返要求先减速至零。
    for (Index row = 1; row < edges; ++row) {
        const auto incoming = directions.row(row - 1);
        const auto outgoing = directions.row(row);
        const double turn = (outgoing - incoming).norm();
        if (turn > 0.0) {
            const double extent_m = std::min(lengths_m(row - 1), lengths_m(row));
            const double corner_m_s = std::sqrt(acceleration * extent_m / turn);
            speed(row) = std::min(cruise_m_s, corner_m_s);
        }
        if (incoming.dot(outgoing) <= -1.0 + std::numeric_limits<double>::epsilon()) {
            speed(row) = 0.0;
        }
    }

    // 前向限制加速，后向限制制动。不能通过改写给定的端速掩盖不可达条件。
    const auto reachable = [&](double from, Index edge) {
        return std::sqrt(from * from + 2.0 * acceleration * lengths_m(edge));
    };
    for (Index edge = 0; edge < edges; ++edge) {
        speed(edge + 1) = std::min(speed(edge + 1), reachable(speed(edge), edge));
    }
    for (Index edge = edges; edge > 0; --edge) {
        speed(edge - 1) = std::min(speed(edge - 1), reachable(speed(edge), edge - 1));
    }
    if (speed(0) < start || speed(edges) < finish) {
        return std::nullopt;
    }
    return speed;
}

/** @brief 对无时间戳路径逐边积分梯形或三角形速度剖面。
 * @param path 含首尾、已校验的世界系路径。
 * @param request 物理端点和有效限值。
 * @param cruise_fraction 速度上限的正比例，最大为一。
 * @return 从零开始的到达秒数，退化边或端速不可达返回空。
 */
template<int Degree>
std::optional<Eigen::VectorXd> pathTimes(const GuidePath &path, const Problem<Degree> &request,
                                        double cruise_fraction) {
    const Index edges = path.samples_m.rows() - 1;
    const Points chords = path.samples_m.bottomRows(edges) - path.samples_m.topRows(edges);
    const Eigen::VectorXd lengths_m = chords.rowwise().norm();
    if (!lengths_m.allFinite() || lengths_m.minCoeff() <= 0.0) {
        return std::nullopt;
    }
    const Points directions = chords.array().colwise() / lengths_m.array();
    const double cruise = cruise_fraction * request.policy.speed_m_s;
    const auto speed = speedEnvelope(directions, lengths_m, request, cruise);
    if (!speed) {
        return std::nullopt;
    }

    // 同一走廊内折线的实际距离全部计入，不能用两端直线距离覆盖弯折。
    const double acceleration = request.policy.acceleration_m_s2;
    Eigen::VectorXd stamps = Eigen::VectorXd::Zero(edges + 1);
    for (Index edge = 0; edge < edges; ++edge) {
        const double start = (*speed)(edge);
        const double finish = (*speed)(edge + 1);
        const double peak_squared = acceleration * lengths_m(edge) + 0.5 * (start * start + finish * finish);
        const double peak = std::min(cruise, std::sqrt(peak_squared));
        const double ramp_s = (2.0 * peak - start - finish) / acceleration;
        const double flat_m = std::max(0.0, (peak_squared - peak * peak) / acceleration);
        stamps(edge + 1) = stamps(edge) + ramp_s + flat_m / peak;
    }
    return stamps;
}

}  // namespace detail

/** @brief 从有序前端样本构建世界系引导内点和各段初始秒数，不读旧 guide，不增加决策变量。
 * @param request 同一世界系的端点、走廊、事件和限值，允许尚无引导数据。
 * @param path 结点由前端按路径顺序绑定，时间戳若存在则优先采用且不得静默替换。
 * @param minimum_s 每个求解段的严格时长下界（秒）。
 * @param cruise_fraction 无时间路径的巡航比例，范围 (0,1]。
 * @return 独立物理种子。绑定或时间无效、端点不符、事件越界等返回空，成功仍须验证生成曲线。
 */
template<int Degree>
std::optional<Variables> makeGuide(const Problem<Degree> &request, const GuidePath &path,
                                   double minimum_s, double cruise_fraction) {
    constexpr double endpoint_tolerance_m = 1e-8;
    if (!path.isValid() || !request.policy.isValid() || !request.head.allFinite() || !request.tail.allFinite()
        || request.corridors.size() + 1 != path.knots.size() || !(minimum_s > 0.0)
        || !(cruise_fraction > 0.0 && cruise_fraction <= 1.0)) {
        return std::nullopt;
    }
    const Vector first = path.samples_m.row(path.knots.front()).transpose();
    const Vector last = path.samples_m.row(path.knots.back()).transpose();
    if ((first - request.head.col(Position)).norm() > endpoint_tolerance_m
        || (last - request.tail.col(Position)).norm() > endpoint_tolerance_m) {
        return std::nullopt;
    }

    // 带时路径按绑定索引差分，同一时钟原点的平移对初始时长无影响。
    auto stamps = path.stamps_s;
    if (!stamps) {
        stamps = detail::pathTimes(path, request, cruise_fraction);
    }
    if (!stamps || !stamps->allFinite()) {
        return std::nullopt;
    }
    const Index pieces = static_cast<Index>(request.corridors.size());
    Variables guide;
    guide.durations_s.resize(pieces);
    guide.points_m.resize(pieces - 1, path.samples_m.cols());
    for (Index piece = 0; piece < pieces; ++piece) {
        const Index begin = path.knots[piece];
        const Index end = path.knots[piece + 1];
        guide.durations_s(piece) = (*stamps)(end) - (*stamps)(begin);
        if (piece > 0) {
            guide.points_m.row(piece - 1) = path.samples_m.row(begin);
        }
    }

    // 不自动合并短段，避免破坏走廊绑定或将固定事件移出时域。
    if (!guide.isValid() || guide.durations_s.minCoeff() <= minimum_s) {
        return std::nullopt;
    }
    const double total_s = guide.durations_s.sum();
    if (!std::isfinite(total_s)) {
        return std::nullopt;
    }
    for (const auto &event : request.events) {
        if (!event.isValid() || event.elapsed_s > total_s) {
            return std::nullopt;
        }
    }
    return guide;
}

/** @brief 回放已有请求的几何折线，显式忽略原时长，每个结点绑定一个现有路点。
 * @param request 合法的世界系参考请求。
 * @param minimum_s 物理段秒数严格下界。
 * @param cruise_fraction 物理速度上限的巡航比例。
 * @return 从折线生成的新种子，非法输入或时间分配失败返回空。
 */
template<int Degree>
std::optional<Variables> retimePolyline(const Problem<Degree> &request, double minimum_s, double cruise_fraction) {
    if (!request.isValid()) {
        return std::nullopt;
    }
    GuidePath path;
    const Index pieces = static_cast<Index>(request.corridors.size());
    path.samples_m.resize(pieces + 1, Vector::RowsAtCompileTime);
    path.knots.reserve(pieces + 1);
    for (Index knot = 0; knot <= pieces; ++knot) {
        path.samples_m.row(knot) = guideKnot(request, knot).transpose();
        path.knots.push_back(knot);
    }
    return makeGuide(request, path, minimum_s, cruise_fraction);
}

}  // namespace motion_planner::optimization
