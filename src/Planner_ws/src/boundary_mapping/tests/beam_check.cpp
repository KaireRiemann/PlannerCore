#include "frontier_manager/evaluation/assessment.hpp"
#include <algorithm>
#include <iostream>

using namespace mapping::beams;
using namespace history;
namespace {
const Key target{{-1, 0, 0}, 1};
constexpr double width_m = 0.25;

/** @brief 发布构建也执行断言，失败即终止测试。
 * @param passed 判断条件。
 * @param message 失败说明。
 */
void require(bool passed, const std::string &message) {
    if (!passed) {
        throw std::runtime_error(message);
    }
}

/** @brief 构造面前已确认的自由走廊，面后四格作为收益区。
 * @param gain 本次确认的目标格数量。
 * @param risk 当前帧目标是否有弱命中。
 * @return 只读历史与观测快照。
 */
Snapshot corridor(int gain = 0, bool risk = false) {
    std::vector<Span> known;
    for (int x = -16; x < 0; ++x) {
        for (int y = -12; y <= 12; ++y) {
            known.push_back({{x, y, 0}, 1, State::Free});
        }
    }
    for (int x = 0; x < gain; ++x) {
        known.push_back({{x, 0, 0}, 1, State::Free});
    }
    std::vector<Index> hazards;
    if (risk) {
        hazards.push_back(target.target());
    }
    return Snapshot({{-16, -12, 0}, {16, 13, 1}}, width_m, known, hazards);
}

/** @brief 生成四个子面中心的精确世界系测量。
 * @param y_m 雷达侧向位置（米）。
 * @param depth_m 深度（米），空值表示明确无测距。
 * @param mask 实际采样子面。
 * @return 含一至四束的索引。
 */
AngularIndex scan(double y_m, std::optional<double> depth_m = {}, unsigned mask = full_mask) {
    const Vec origin(-3, y_m, width_m / 2);
    std::vector<Ray> rays;
    for (unsigned part = 0; part < subfaces; ++part) {
        if (!(mask & (1u << part))) {
            continue;
        }
        const Vec hit(0, (part & 1 ? 0.75 : 0.25) * width_m, (part & 2 ? 0.75 : 0.25) * width_m);
        rays.push_back({origin, (hit - origin).normalized(), depth_m ? Result::Echo : Result::NoReturn,
                        depth_m.value_or(0.)});
    }
    return AngularIndex(std::move(rays), origin);
}

/** @brief 对目标面执行一次评估。
 * @param evaluator 只读测量与聚合策略。
 * @param[in,out] track 该面独立的跨帧记忆。
 * @param after 观测后快照。
 * @param rays 同批次的方向索引。
 * @return 指定面的任务状态，面缺失时失败。
 */
Rating rate(const Evaluator &evaluator, Track &track, const Snapshot &after, const AngularIndex &rays) {
    for (auto result : evaluator.measure(corridor(), after, rays)) {
        if (result.face.cell == target.cell && result.face.direction == target.direction) {
            if (result.status == Status::Active) {
                evaluator.accumulate(result, track,
                                     Surface{target.cell, target.direction, width_m}.center(),
                                     rays.origin());
            }
            require(result.isValid(), "invalid rating");
            return result;
        }
    }
    throw std::runtime_error("lost face");
}

/** @brief 验证包内时刻插值、外参旋转和平移、跨零方向及非法时间。 */
void checkRegistration() {
    const Pose first{100, Vec::Zero(), Eigen::Quaterniond::Identity()};
    const Pose last{200, Vec(2, 0, 0), Eigen::Quaterniond(Eigen::AngleAxisd(pi / 2, Vec::UnitZ()))};
    Eigen::Isometry3d mount = Eigen::Isometry3d::Identity();
    mount.translation() = Vec::UnitZ();
    const auto pose = interpolate(first, last, 150, mount);
    require(pose && pose->translation().isApprox(Vec(1, 0, 1)) && !interpolate(first, last, 250, mount),
            "pose");
    const auto beam = project(*pose, 9000, 36000, 0, true);
    require(beam && beam->result == Result::NoReturn &&
                beam->direction.isApprox(Vec(1, 1, 0).normalized()),
            "angle");
    require(!project(*pose, 18001, 0, 0, true), "invalid direction");
    const auto opposite =
        AngularIndex({Ray{Vec(2, 0, 0), -Vec::UnitX(), Result::NoReturn, 0}}, Vec(2, 0, 0));
    const auto evidence =
        opposite.query({{0, 0, 0}, 0, width_m}, 0., 8., [](auto, auto, double) { return false; });
    require(evidence.empty_mask == 1, "azimuth wrap");
}
/** @brief 同一子面同时有通畅和被挡的路径，交换输入顺序也不能丢掉冲突。 */
void checkMixedPaths() {
    const Vec origin(-2, 0, 0);
    const Ray lower{origin, Vec(2, 0.03, 0.05).normalized(), Result::NoReturn, 0};
    const Ray upper{origin, Vec(2, 0.04, 0.05).normalized(), Result::NoReturn, 0};
    const Surface face{target.cell, target.direction, width_m};
    const auto blocked = [&](const Vec &, const Vec &unit, double) {
        return unit.isApprox(lower.direction);
    };
    for (bool reverse : {false, true}) {
        std::vector<Ray> rays{lower, upper};
        if (reverse) {
            std::reverse(rays.begin(), rays.end());
        }
        const AngularIndex index(std::move(rays), origin);
        const auto mask = index.query(face, 0., 8., blocked);
        require(mask.empty_mask == 1 && mask.blocked_mask == 1, "conflicting visibility");
    }
}
} // namespace

/** @brief 验证重复、遮挡、未采样、真实进展与休眠唤醒。
 * @return 全部通过返回零，失配抛异常。
 */
int main() {
    checkRegistration();
    checkMixedPaths();
    const auto clear = corridor();
    Evaluator evaluator({});
    Track track;
    for (int frame = 0; frame < 20; ++frame) {
        require(rate(evaluator, track, clear, scan(0)).views == 1, "duplicate view");
    }
    require(rate(evaluator, track, clear, scan(1.5)).status == Status::Active, "premature sleep");
    require(rate(evaluator, track, clear, scan(-1.5)).status == Status::Dormant, "no sleep");
    require(rate(evaluator, track, corridor(0, true), scan(0)).status != Status::Dormant, "weak hit");
    require(rate(evaluator, track, clear, scan(0, 1.)).status == Status::ChangeView, "occlusion");
    require(rate(evaluator, track, clear, scan(0, 4.)).views == 0, "true range");
    for (double lateral : {0., 1.5, -1.5}) {
        require(rate(evaluator, track, clear, scan(lateral, {}, 1)).views == 0, "grazing");
    }
    // 任务边界限制只影响候选，历史与几何仍保留。
    Policy policy;
    policy.domain = Box{{-16, -12, 0}, {0, 13, 1}};
    Evaluator bounded(policy);
    require(rate(bounded, track, clear, scan(0)).status == Status::Outside, "outside task");
    const auto progress = rate(evaluator, track, corridor(2), scan(0, 4.));
    require(progress.status == Status::Resolved && progress.gain == 0.5, "gain");
    std::cout << "beam geometry, viewpoint diversity, coverage, gain and wake passed\n";
    return 0;
}
