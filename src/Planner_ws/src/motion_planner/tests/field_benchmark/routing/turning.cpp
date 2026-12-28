#include "routing/graph.hpp"
#include <algorithm>
#include <queue>

namespace forest {
namespace {
struct Label {
    std::size_t vertex = 0;
    std::optional<std::size_t> parent;
    double arrival_s = std::numeric_limits<double>::infinity();

    /** @brief 标签编号在本次搜索的有向边表内有效。
     * @return 已到达时间有限且非负时为真。
     */
    bool isValid() const {
        return arrival_s >= 0 && std::isfinite(arrival_s);
    }
};

/** @brief 以加速度和三角 jerk 剖面的时间尺度构造转弯代价。
 * @param incoming_m_s 上一条边的参考速度，起点为零。
 * @param outgoing_m_s 下一条边的参考速度。
 * @param acceleration_m_s2 正加速度限值。
 * @param jerk_m_s3 正加加速度限值。
 * @return 速度变化惩罚（秒），未计边内实际运动，不作下界。
 */
double turnSeconds(const nav::Position &incoming_m_s, const nav::Position &outgoing_m_s,
                   double acceleration_m_s2, double jerk_m_s3) {
    const double change_m_s = (outgoing_m_s - incoming_m_s).norm();
    return std::max(change_m_s / acceleration_m_s2, 2 * std::sqrt(change_m_s / jerk_m_s3));
}
}

std::optional<Mission> Roadmap::locate(const nav::Position &start_m, const nav::Position &goal_m) const {
    const auto start = std::find(points_m_.begin(), points_m_.end(), start_m);
    const auto goal = std::find(points_m_.begin(), points_m_.end(), goal_m);
    if (start == points_m_.end() || goal == points_m_.end() || start == goal) {
        return std::nullopt;
    }
    return Mission{static_cast<std::size_t>(start - points_m_.begin()),
                   static_cast<std::size_t>(goal - points_m_.begin())};
}

nav::Path Roadmap::turningPath(Mission mission, double speed_m_s, double acceleration_m_s2,
                               double jerk_m_s3) const {
    if (!mission.isValid(size()) || !(speed_m_s > 0 && acceleration_m_s2 > 0 && jerk_m_s3 > 0) ||
        !std::isfinite(speed_m_s + acceleration_m_s2 + jerk_m_s3)) {
        throw std::invalid_argument("invalid turn model");
    }

    // 每条有向入边一个标签，同一顶点允许不同到达方向。末尾另存静止起点。
    std::vector<std::size_t> offset;
    std::size_t count = 0;
    for (const auto &neighbors : edges_) {
        offset.push_back(count);
        count += neighbors.size();
    }
    std::vector<Label> labels(count + 1);
    const auto root = count;
    labels[root] = {mission.start, std::nullopt, 0};
    using Item = std::pair<double, std::size_t>;
    std::priority_queue<Item, std::vector<Item>, std::greater<Item>> pending;
    const auto remaining = [&](std::size_t index) {
        return (points_m_[mission.goal] - points_m_[index]).norm() / speed_m_s;
    };
    pending.emplace(remaining(mission.start), root);
    std::optional<std::size_t> finish;

    // 欧氏距离除名义速度对本图非负转弯代价一致。等长轴向和对角边均用真实长度。
    while (!pending.empty()) {
        const auto [estimate_s, current] = pending.top();
        pending.pop();
        const auto &label = labels[current];
        const auto here = label.vertex;
        if (estimate_s > label.arrival_s + remaining(here)) {
            continue;
        }
        if (here == mission.goal) {
            finish = current;
            break;
        }
        nav::Position incoming = nav::Position::Zero();
        if (label.parent) {
            const auto previous = labels[*label.parent].vertex;
            incoming = speed_m_s * (points_m_[here] - points_m_[previous]).normalized();
        }

        for (std::size_t slot = 0; slot < edges_[here].size(); ++slot) {
            const auto next = edges_[here][slot];
            const nav::Position chord = points_m_[next] - points_m_[here];
            const nav::Position outgoing = speed_m_s * chord.normalized();
            const double turn_s = turnSeconds(incoming, outgoing, acceleration_m_s2, jerk_m_s3);
            const double arrival_s = label.arrival_s + chord.norm() / speed_m_s + turn_s;
            const auto target = offset[here] + slot;
            if (arrival_s < labels[target].arrival_s) {
                labels[target] = {next, current, arrival_s};
                pending.emplace(arrival_s + remaining(next), target);
            }
        }
    }

    // 末端由恒定参考速到零速的代价与方向无关，可从排序中消去。
    if (!finish || !labels[*finish].isValid()) {
        throw std::logic_error("missing turn-aware route");
    }
    nav::Path path;
    for (auto index = finish; index; index = labels[*index].parent) {
        path.push_back(points_m_[labels[*index].vertex]);
    }
    std::reverse(path.begin(), path.end());
    return path;
}
}
