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
    Eigen::VectorXd boundary{};  // 无量纲附加坐标，固定边界时不分配内存。

    /** @brief 检查内部位置行数和严格正时间网格。
     * @return M 段、M−1 个内点且数值有限时为真。
     */
    bool isValid() const {
        return boundary.allFinite() && durations_s.size() == points_m.rows() + 1 && points_m.allFinite()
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

/** 端点值或对一个归一化参数的导数，列为物理时间导数。 */
template<int Degree>
struct BoundaryPair {
    using Endpoint = typename trajectory::NUBSTrajectory<3, Degree>::Endpoint;
    Endpoint head = Endpoint::Zero();
    Endpoint tail = Endpoint::Zero();
    double cost = 0;

    /** @brief 校验两个端点和直接代价或其导数。
     * @return 全部有限时为真。
     */
    bool isValid() const {
        return head.allFinite() && tail.allFinite() && std::isfinite(cost);
    }
};

/** 低维边界映射的值与雅可比。时间列为对总物理时长的偏导，附加列与种子同序。 */
template<int Degree>
struct BoundaryJet {
    BoundaryPair<Degree> value;
    BoundaryPair<Degree> duration;
    std::vector<BoundaryPair<Degree>> columns;

    /** @brief 检查本次映射的输出维度和数值。
     * @param count 优化器冻结的附加维数。
     * @return 缺列或非有限时拒绝试探。
     */
    bool isValid(Index count) const {
        return static_cast<Index>(columns.size()) == count && value.isValid() && duration.isValid()
            && std::all_of(columns.begin(), columns.end(), [](const auto &column) {
                return column.isValid();
            });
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
    // 纯映射按总秒数和附加坐标更新名义边界及微分。回调只借用本次试探，捕获须冻结。
    std::function<void(double, const Eigen::VectorXd &, BoundaryJet<Degree> &)> boundary;

    /** @brief 在世界系恢复试探点的实际首尾状态，固定边界直接使用名义值。
     * @param state 内点、物理秒数和归一化边界坐标。
     * @return 自持有的映射及导数，非法变量或映射抛异常。
     */
    BoundaryJet<Degree> resolve(const Variables &state) const {
        if (state.boundary.size() != guide.boundary.size() || !state.isValid()) {
            throw std::invalid_argument("invalid boundary coordinates");
        }
        BoundaryJet<Degree> jet;
        jet.value.head = head;
        jet.value.tail = tail;
        if (boundary) {
            jet.columns.resize(state.boundary.size());
            const double duration_s = state.durations_s.sum();
            if (!std::isfinite(duration_s)) {
                throw std::domain_error("invalid boundary time");
            }
            boundary(duration_s, state.boundary, jet);
        }
        if (!jet.isValid(state.boundary.size())) {
            throw std::domain_error("invalid boundary mapping");
        }
        return jet;
    }
    std::vector<Corridor> corridors;
    Policy policy;
    std::vector<Functional> integrals;
    std::vector<Event> events;

    /** @brief 固定世界系、段归属和首尾物理导数，检查离线求解输入。
     * @return 每段有非空合法半空间集且回调齐全时为真，不预设初值可行。
     */
    bool isValid() const {
        if ((!boundary && guide.boundary.size()) || !guide.isValid() || !head.allFinite() || !tail.allFinite() || !policy.isValid()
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
