#include "map_manager/frontier_session.hpp"
#include "map_manager/map_manager.hpp"
#include <filesystem>
#include <iostream>
#include <unistd.h>

using namespace mapping::beams;
using namespace mapping;
namespace {
const Key east{{-1, 0, 0}, 1};
const Point start{-0.125, 0.125, 0.125};
const Point far_position{40.125, 0.125, 0.125};
constexpr double width_m = 0.25;

/** @brief 失败时保留测试文件，避免 Release 构建忽略断言。
 * @param success 待检查的条件。
 * @param reason 失败描述，借用至返回。
 */
void require(bool success, const std::string &reason) {
    if (!success) {
        throw std::runtime_error(reason);
    }
}

/** @brief 模拟单帧后端测量。静态无覆盖帧也要恢复以往计数。
 * @param[in,out] session 单写线程中的观测窗口。
 * @param revision 采样时几何代号。
 * @param lateral_m 横向视点位置（米）。
 * @param mask 本批无回波子面覆盖位图。
 * @return 应用后的目标面评级。
 */
Rating sample(FrontierSession &session, uint64_t revision, double lateral_m, unsigned mask) {
    std::vector<Rating> rows(1);
    rows.front().face = east;
    rows.front().evidence.empty_mask = mask;
    session.apply(rows, Vec(-3, lateral_m, width_m / 2), revision);
    return rows.at(0);
}

/** @brief 真实滚动缓冲跨块、重叠滑动和完全换出再回访。
 * @param path 本测试新建的历史库。
 * @param config 已校验的米制建图设置。
 */
void traverse(const std::string &path, const Config &config) {
    Mapper map(config, path, "flight");
    FrontierSession session(map.viewStore(), {}, config.resolution);
    const Point echo{-3.625, 0.125, 0.125};
    map.integrate(start, {echo});
    map.integrate(start, {echo});
    require(map.historical(east.cell) == State::Free && map.historical(east.target()) == State::Unknown,
            "missing test face");
    auto revision = session.move(map.window());

    // 同一处补齐子面，重复一百帧不再产生额外写入。
    constexpr unsigned partial = 3;
    require(sample(session, revision, 0, partial).views == 0, "partial coverage");
    require(sample(session, revision, 0, full_mask ^ partial).views == 1, "merge");
    const auto baseline = session.stats();
    for (int repeat = 0; repeat < 100; ++repeat) {
        require(sample(session, revision, 0, full_mask).views == 1, "duplicate");
    }
    require(session.stats().writes == baseline.writes && session.stats().reads == baseline.reads,
            "duplicate I/O");

    // 先移动一个块，原记录留在重叠区。完整换出后内存释放，记录仍在库内。
    require(map.integrate({0.125, 0.125, 0.125}, {}).shifted, "overlap");
    revision = session.move(map.window());
    require(sample(session, revision, 1.5, full_mask).views == 2 &&
                session.stats().reads == baseline.reads,
            "reloaded overlap");
    map.integrate(far_position, {});
    session.move(map.window());
    require(session.stats().resident_faces == 0, "eviction");
    require(map.integrate(start, {}).restored > 0, "restore geometry");
    revision = session.move(map.window());
    require(sample(session, revision, 0, 0).views == 2 && session.stats().reads == baseline.reads + 1,
            "lost partial track after slide");
}

/** @brief 用相同地图标识多次重开，检查独立视点延续、休眠查询及唤醒。
 * @param path 已包含两个独立视点的历史库。
 * @param config 生成测试面采用的原配置。
 */
void restart(const std::string &path, const Config &config) {
    const auto block = blockOf(east.cell);
    {
        Mapper map(config, path, "flight");
        FrontierSession session(map.viewStore(), {}, config.resolution);
        map.integrate(start, {});
        const auto revision = session.move(map.window());
        const auto next = sample(session, revision, -1.5, full_mask);
        require(next.views == 3 && next.status == Status::Dormant, "restart before sleep");
        map.integrate(far_position, {});
        session.move(map.window());
        require(map.historyMap().ready(block, 0).size() + 1 ==
                    map.historyMap().candidates(block).size(),
                "global dormant filter");
    }
    {
        Mapper map(config, path, "flight");
        FrontierSession session(map.viewStore(), {}, config.resolution);
        map.integrate(start, {});
        const auto revision = session.move(map.window());
        const Rating restored = sample(session, revision, 0, 0);
        require(restored.status == Status::Dormant && restored.multi_coverage == 1 &&
                    session.stats().writes == 0,
                "restart after sleep");

        // 真实增益撤销休眠，同时移除最后一个观测页。
        std::vector<Rating> rows(1);
        rows.front().face = east;
        rows.front().gain = 0.25;
        session.apply(rows, Vec(-3, 0, 0), revision);
        require(rows.front().status == Status::Active && map.viewStore().load(block).empty(),
                "gain did not wake");
    }
}

/** @brief 模拟后台结果晚到、同址重建、无关面保留以及极小缓存旁路。
 * @param budget 允许缓存的面数，分别测试可驻留与整页溢出。
 */
void staleResult(size_t budget) {
    History db(":memory:", "generation");
    Policy policy;
    policy.capacity = budget;
    FrontierSession session(db.viewStore(), policy, width_m);
    db.commit({{east.cell, State::Free}});
    const Box window{{-N, -N, -N}, {N, N, N}};
    const auto revision = session.move(window);
    Rating original;
    original.face = east;
    original.evidence.empty_mask = full_mask;
    Rating other = original;
    other.face.direction = 5;
    std::vector<Rating> rows{original, other};
    session.apply(rows, Vec(-3, 0, 0), revision);
    require(session.stats().isValid(policy.capacity) &&
                db.viewStore().load(blockOf(east.cell)).size() == 2,
            "budget discarded evidence");

    // 同一面消失又重建，旧结果不能复活。另一法向的有效观测仍可归并。
    db.commit({{east.target(), State::Occupied}});
    db.commit({{east.target(), State::Unknown}});
    session.move(window);
    const auto reads = session.stats().reads;
    rows = {original, other};
    session.apply(rows, Vec(-3, 1.5, 0), revision);
    require(rows.size() == 1 && rows.front().views == 2 && session.stats().stale == 1, "stale batch");
    if (budget >= rows.size() + 1) {
        require(session.stats().reads == reads, "unnecessary reload after neighbor change");
    }
    require(!db.viewStore().load(blockOf(east.cell)).count(faceId(east.cell, east.direction)),
            "resurrected retired face");
}
} // namespace

/** @brief 执行观测记忆与滚动地图联合检查。
 * @return 成功返回零，失败抛出异常。
 */
int main() {
    Config config;
    config.resolution = width_m;
    config.blind = 0;
    config.blocks = {3, 3, 3};
    const auto path = std::filesystem::temp_directory_path() /
                      ("frontier-flight-" + std::to_string(getpid()) + ".sqlite");
    require(!std::filesystem::exists(path), "fixture collision");
    traverse(path.string(), config);
    restart(path.string(), config);
    staleResult(1);
    staleResult(2);
    std::filesystem::remove(path);
    std::cout << "PASS overlap, eviction, re-entry, restart, late measurements and wake\n";
    return 0;
}
