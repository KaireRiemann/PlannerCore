#pragma once

#include <motion_planner/trajectory/minimum_energy.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

namespace motion_planner::optimization {

using Vector = Eigen::Vector3d;
using Points = Eigen::Matrix<double, Eigen::Dynamic, 3>;
using Index = Eigen::Index;
enum Rank : int { Position, Velocity, Acceleration, Jerk, RankCount };
enum class Mode { Dense, FullHull, Hierarchical };
constexpr int max_depth = 6;
using Jet = std::array<Vector, RankCount>;
using Scales = std::array<double, RankCount>;

struct Plane {
    Vector normal = Vector::Zero();
    double offset_m = 0.0;

    /** @brief 约定法向朝外，内部满足 n·x+b≤0。
     * @return 单位法向与米制偏移均有效时为真。
     */
    bool isValid() const {
        constexpr double unit_tolerance = 1e-10;
        return normal.allFinite() && std::abs(normal.squaredNorm() - 1.0) <= unit_tolerance
            && std::isfinite(offset_m);
    }
};

using Corridor = std::vector<Plane>;

struct Variables {
    Points points_m;
    Eigen::VectorXd durations_s;

    /** @brief 检查内部位置行数和严格正时间网格。
     * @return M 段、M−1 个内点且数值有限时为真。
     */
    bool isValid() const {
        return durations_s.size() == points_m.rows() + 1 && points_m.allFinite()
            && durations_s.allFinite() && durations_s.minCoeff() > 0.0;
    }
};

struct Weights {
    double energy = 1.0;
    double time = 1.0;
    double attraction = 0.0;
    double time_ratio = 0.0;
    Scales penalty{};

    /** @brief 各项权重独立，零权重只消除软代价，不决定验证要求。
     * @return 权重均非负有限时为真。
     */
    bool isValid() const {
        const auto valid = [](double value) {
            return std::isfinite(value) && value >= 0.0;
        };
        return valid(energy) && valid(time) && valid(attraction) && valid(time_ratio)
            && std::all_of(penalty.begin(), penalty.end(), valid);
    }
};

struct Policy {
    Mode mode = Mode::Hierarchical;
    int depth = 2;
    int intervals = 15;
    double smoothing = 0.01;
    double position_scale_m = 1.0;
    double soft_margin_m = 0.0;
    double speed_m_s = 4.0;
    double acceleration_m_s2 = 4.0;
    double jerk_m_s3 = 12.0;
    Weights weights;

    /** @brief 获取物理导数平方上限，位置槽仅用于索引对齐。
     * @return 按 PVAJ 顺序排列的平方上限。
     */
    Scales limitsSquared() const {
        return {0.0, speed_m_s * speed_m_s, acceleration_m_s2 * acceleration_m_s2,
                jerk_m_s3 * jerk_m_s3};
    }

    /** @brief 检查分辨率、归一尺度和物理限值。
     * @return 所有启用模式均可安全构造固定计算拓扑时为真。
     */
    bool isValid() const {
        const auto positive = [](double value) {
            return std::isfinite(value) && value > 0.0;
        };
        const auto bounds = limitsSquared();
        const bool supported = mode == Mode::Dense || mode == Mode::FullHull || mode == Mode::Hierarchical;
        return supported && depth >= 0 && depth <= max_depth && intervals > 0
            && intervals < std::numeric_limits<int>::max() && positive(smoothing)
            && positive(position_scale_m) && soft_margin_m >= 0.0 && std::isfinite(soft_margin_m)
            && positive(speed_m_s) && positive(acceleration_m_s2) && positive(jerk_m_s3)
            && std::all_of(bounds.begin() + Velocity, bounds.end(), positive) && weights.isValid();
    }
};

/** 一次世界系采样。时刻以切换点为原点，单位秒。 */
struct Sample {
    Index piece = 0;
    double elapsed_s = 0.0;
    Jet state{Vector::Zero(), Vector::Zero(), Vector::Zero(), Vector::Zero()};

    /** @brief 检查时间和采样状态。
     * @return 段号、时间及各阶物理导数合法时为真。
     */
    bool isValid() const {
        return piece >= 0 && elapsed_s >= 0.0 && std::isfinite(elapsed_s)
            && std::all_of(state.begin(), state.end(), [](const Vector &value) {
                return value.allFinite();
            });
    }
};

struct Differential {
    double cost = 0.0;
    double explicit_time = 0.0;
    Jet state{Vector::Zero(), Vector::Zero(), Vector::Zero(), Vector::Zero()};

    /** @brief 检查用户泛函的标量值及条件偏导。
     * @return 代价、固定状态时间偏导及 PVAJ 偏导均有限时为真。
     */
    bool isValid() const {
        return std::isfinite(cost) && std::isfinite(explicit_time)
            && std::all_of(state.begin(), state.end(), [](const Vector &value) {
                return value.allFinite();
            });
    }
};

// 回调按值返回未乘求积权重的代价与偏导，捕获的外部参考须在整次求解内不变。
using Functional = std::function<Differential(const Sample &)>;

struct Event {
    double elapsed_s = 0.0;
    Functional evaluate;

    /** @brief 验证切换时刻后的事件定义。
     * @return 时间非负有限且存在回调时为真。
     */
    bool isValid() const {
        return std::isfinite(elapsed_s) && elapsed_s >= 0.0 && evaluate;
    }
};

template<int Degree>
struct Problem {
    static_assert(Degree >= 5, "PVAJ objectives require at least quintic splines");
    using Curve = trajectory::NUBSTrajectory<3, Degree>;
    using Endpoint = typename Curve::Endpoint;
    Endpoint head = Endpoint::Zero();
    Endpoint tail = Endpoint::Zero();
    Variables guide;
    std::vector<Corridor> corridors;
    Policy policy;
    std::vector<Functional> integrals;
    std::vector<Event> events;

    /** @brief 固定世界系、段归属和首尾物理导数，检查离线求解输入。
     * @return 每段有非空合法半空间集且回调齐全时为真，不预设初值可行。
     */
    bool isValid() const {
        if (!guide.isValid() || !head.allFinite() || !tail.allFinite() || !policy.isValid()
            || corridors.size() != static_cast<std::size_t>(guide.durations_s.size())) {
            return false;
        }
        for (const auto &region : corridors) {
            if (region.empty() || !std::all_of(region.begin(), region.end(), [](const Plane &plane) {
                    return plane.isValid();
                })) {
                return false;
            }
        }
        return std::all_of(integrals.begin(), integrals.end(), [](const Functional &term) {
            return bool(term);
        }) && std::all_of(events.begin(), events.end(), [](const Event &event) {
            return event.isValid();
        });
    }
};

}  // namespace motion_planner::optimization
