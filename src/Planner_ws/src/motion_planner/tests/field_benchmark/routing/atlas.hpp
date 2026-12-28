#pragma once
#include "geometry/field.hpp"
#include <algorithm>
#include <optional>

namespace forest {
using Seeds = std::vector<nav::Path>;
enum class Relation { Distinct, Equivalent, Undecided };

struct Representatives {
    Relation relation = Relation::Undecided;
    Seeds paths_m;

    /** @brief 验证每个已返回的通道代表有两个以上端点。
     * @return 未决允许没有可用代表。
     */
    bool isValid() const {
        return std::all_of(paths_m.begin(), paths_m.end(), [](const auto &path) {
            return path.size() >= 2 && path.front().allFinite() && path.back().allFinite();
        });
    }
};

/** @brief 对所有折线共用一次完整风险索引，任一种子失败则整体拒绝。
 * @param map 冻结地图。
 * @param query 原机体查询。
 * @param paths_m 同一任务的世界系折线（米）。
 * @return 通过全图审计的共享场，非法输入、生成或审计失败时为空。
 */
std::optional<Field> jointField(const nav::MapView &map, const nav::Query &query,
                                const Seeds &paths_m);

/** @brief 在指定深度分类拓扑并重新验证代表折线的原图扫掠。
 * @param map 冻结地图。
 * @param query 原机体查询。
 * @param field 本任务已经审计的联合场。
 * @param primary 第一条世界系折线，提供目标和起点。
 * @param depth_m 非负场深度（米）。
 * @return 限定在本覆盖的通道关系和可用候选，超时或错误时为空。
 */
std::optional<Representatives> channels(const nav::MapView &map, const nav::Query &query,
                                         const Field &field, const nav::Path &primary, double depth_m);
}
