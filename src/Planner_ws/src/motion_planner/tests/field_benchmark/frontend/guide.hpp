#pragma once
#include "geometry/field.hpp"

namespace forest {
struct Guide {
    nav::Path raw_m;
    nav::Path points_m;
    bool fallback = false;
    bool final = false;

    /** @brief 检查同一世界系的搜索和简化端点。
     * @return 具有至少一条弦且未移动端点时为真。
     */
    bool isValid() const {
        return raw_m.size() >= 2 && points_m.size() >= 2 && raw_m.front() == points_m.front()
            && raw_m.back() == points_m.back();
    }
};

/** @brief 按在线搜索参数和余量回退规则提取已检折线，不调用任何走廊生成器。
 * @param map 当前帧的冻结地图。
 * @param body 原图证据时刻及机体半边长（米）。
 * @param origin 世界系起点（米）。
 * @param goal 世界系目标点（米）。
 * @return 可用的局部引导及实际终点标志，两种搜索均失败时为空。
 */
std::optional<Guide> searchGuide(const nav::MapView &map, const nav::Query &body,
                                 const nav::Position &origin, const nav::Position &goal);

/** @brief 独立核对简化弦及机体包络，仅供离线对照。
 * @param map 当前快照。
 * @param query 搜索时的余量和时间。
 * @param raw_m 有序世界系折线（米）。
 * @return 同端点的最长可见弦序列，输入或单边无效时为空。
 */
nav::Path simplify(const nav::MapView &map, const nav::Query &query, const nav::Path &raw_m);

/** @brief 扣除机体外包后的合法中心范围。
 * @param map 当前帧只读快照。
 * @param body 物理机体查询，单位米。
 * @return 世界系米制闭盒。
 */
nav::Box workspace(const nav::MapView &map, const nav::Query &body);
}
