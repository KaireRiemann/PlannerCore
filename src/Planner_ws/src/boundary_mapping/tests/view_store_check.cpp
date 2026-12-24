#include "global_history_map/history_storage.hpp"
#include "global_history_map/view_store.hpp"
#include <filesystem>
#include <iostream>
#include <sqlite3.h>
#include <unistd.h>

using namespace history;
namespace {
constexpr int plus_x = 1;
constexpr int plus_z = 5;
constexpr unsigned complete = 15;
const Index corner{-1, 0, -1};
const Block owner = blockOf(corner);

/** @brief 在发布构建中也强制执行回归断言。
 * @param valid 待核验的不变量。
 * @param reason 失败信息，调用期间只读借用。
 */
void require(bool valid, const std::string &reason) {
    if (!valid) {
        throw std::runtime_error(reason);
    }
}

/** @brief 构造同一帧共享的三个世界系视点。
 * @return 已满足默认休眠条件的轨迹副本。
 */
Track sleeping() {
    Track track;
    for (double lateral_m : {0., 1.5, -1.5}) {
        track.views.push_back({Eigen::Vector3d(-3.25, lateral_m, -0.125), complete});
    }
    track.dormant = true;
    return track;
}

/** @brief 验证字典去重、长引用和截断拒绝。 */
void codec() {
    ViewPage page;
    constexpr int faces = N * N;
    for (int index = 0; index < faces; ++index) {
        page.emplace(index, sleeping());
    }
    const auto shared = packViews(page);
    require(shared.size() < faces && unpackViews(shared).size() == faces, "lost repeat compression");

    // 同一组重复视点中间改变一位，不能让相邻面错误继承。
    auto split = page;
    constexpr int middle = faces / 2;
    split.at(middle).views.front().mask = 1;
    const auto restored = unpackViews(packViews(split));
    require(restored.size() == faces && restored.at(middle).views.front().mask == 1 &&
                restored.at(middle + 1).views.front().mask == complete,
            "split run");
    for (auto &[id, track] : page) {
        track.views.front().origin_m.x() += id;
    }
    auto data = packViews(page);
    const auto decoded = unpackViews(data);
    require(decoded.size() == page.size(), "face count");
    for (const auto &[id, track] : page) {
        const auto &actual = decoded.at(id);
        require(actual.dormant && actual.views.size() == track.views.size(), "status");
        for (size_t index = 0; index < track.views.size(); ++index) {
            require(actual.views[index].origin_m == track.views[index].origin_m &&
                        actual.views[index].mask == complete,
                    "view mismatch");
        }
    }

    // 丢失最后一个引用，不能把不完整的观测当成有效休眠。
    data.pop_back();
    try {
        unpackViews(data);
        throw std::logic_error("accepted truncated payload");
    } catch (const std::runtime_error &) {
    }
    std::cout << "shared_faces=" << faces << " shared_bytes=" << shared.size() << "\n";
}

/** @brief 用临时触发器注入几何写失败，验证此前的观测删除也回滚。
 * @param path 本次测试独占的 SQLite 文件。
 * @param[in,out] map 单线程使用的历史库。
 */
void rollback(const std::string &path, History &map) {
    sqlite3 *connection = nullptr;
    require(sqlite3_open(path.c_str(), &connection) == SQLITE_OK, "injector");
    std::unique_ptr<sqlite3, decltype(&sqlite3_close)> guard(connection, sqlite3_close);
    constexpr auto fail =
        "CREATE TRIGGER fail BEFORE INSERT ON blocks BEGIN SELECT RAISE(ABORT,'fail'); END";
    require(sqlite3_exec(connection, fail, nullptr, nullptr, nullptr) == SQLITE_OK, "trigger");
    const auto revision = map.viewStore().revision();
    try {
        map.commit({{{0, 0, -1}, State::Occupied}});
        throw std::logic_error("commit did not fail");
    } catch (const std::runtime_error &) {
    }
    require(sqlite3_exec(connection, "DROP TRIGGER fail", nullptr, nullptr, nullptr) == SQLITE_OK,
            "drop");
    require(map.viewStore().revision() == revision && map.viewStore().load(owner).size() == 2 &&
                map.at({0, 0, -1}) == State::Unknown,
            "transaction rollback");
}

/** @brief 检查多次开关库、重试正交、跨块面删除及同址重建。
 * @param path 全新 SQLite 路径。
 */
void reopen(const std::string &path) {
    constexpr auto identity = "view-test";
    const auto east = faceId(corner, plus_x);
    const auto up = faceId(corner, plus_z);
    {
        History map(path, identity, 1);
        map.commit({{corner, State::Free}});
        auto &store = map.viewStore();
        store.activate("test-policy");
        store.save({{owner, {{east, sleeping()}, {up, sleeping()}}}});
        require(map.attempted({corner, 0}, 42), "retry");
        require(map.candidates(owner).size() == 6 && map.ready(owner, 41).size() == 3, "retry filter");
        rollback(path, map);
    }
    {
        // 即使重新打开时未开启雷达旁路，也必须清理已经失效的记录。
        History map(path, identity, 0);
        auto &store = map.viewStore();
        require(map.ready(owner, 42).size() == 4, "persistent sleep");
        const auto revision = store.revision();
        map.commit({{{0, 0, -1}, State::Occupied}});
        map.commit({{{0, 0, -1}, State::Unknown}});
        require(!store.unchanged(revision, owner, east) && store.unchanged(revision, owner, up),
                "lost generation");
        require(map.ready(owner, 42).size() == 5 && store.load(owner).count(up), "reborn face");
        map.commit({{{-1, 0, 0}, State::Free}});
        require(store.load(owner).empty(), "stale z face");
        try {
            store.activate("incompatible");
            throw std::logic_error("accepted changed policy");
        } catch (const std::runtime_error &) {
        }
    }
}
} // namespace

/** @brief 独立检查观测表读写与事务语义。
 * @return 成功返回零，断言失败则异常退出并留存现场。
 */
int main() {
    codec();
    const auto path =
        std::filesystem::temp_directory_path() / ("diff-view-" + std::to_string(getpid()) + ".sqlite");
    require(!std::filesystem::exists(path), "fixture collision");
    reopen(path.string());
    std::filesystem::remove(path);
    return 0;
}
