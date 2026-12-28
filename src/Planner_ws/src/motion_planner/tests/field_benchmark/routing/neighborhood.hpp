#pragma once
#include "frontend/guide.hpp"
#include <bitset>
#include <map>

namespace forest {
/** 世界格点上一环的有向边认证，正反例均缓存。 */
struct Neighborhood {
    static constexpr int side = 3;
    static constexpr int stencil = side * side * side;
    static constexpr int width = side + 1;
    std::bitset<width * width * width> free;
    std::bitset<stencil> tested;
    std::bitset<stencil> clear;

    /** @brief 核对未检查过的方向从不被标成可行。
     * @return 通过集合包含于检查集合时为真。
     */
    bool isValid() const {
        return (clear & ~tested).none();
    }
};

/** 单线程缓存，固定世界坐标轴和网格原点。每次遍历只保留上代与当前可达点。 */
class EdgeCache {
    using Key = std::array<int, nav::Position::RowsAtCompileTime>;
    using Stars = std::map<Key, Neighborhood>;
    Stars previous_;
    Stars current_;
    double resolution_m_ = 0;
    double half_extent_m_ = 0;

public:
    std::size_t hits = 0;
    std::size_t checks = 0;

    /** @brief 开始新一帧。只接受体素内有充分数值间隔的轴对齐机体。
     * @param map 与下一次访问同代的地图。
     * @param body 当前时刻证据和机体半边长（米）。
     */
    void begin(const nav::MapView &map, const nav::Query &body);

    /** @brief 重读 4³ 个风险位，完全一致才继承已测方向。
     * @param map 当前帧。
     * @param body 同帧机体与证据查询。
     * @param center 世界格点整坐标。
     * @return 仅本轮有效的可写缓存，未测方向仍需原图连续扫掠。
     */
    Neighborhood &visit(const nav::MapView &map, const nav::Query &body,
                        const mapping::planning::GridIndex &center);

    /** @brief 判断缓存规格和计数是否可用。
     * @return 已初始化且统计合法时为真。
     */
    bool isValid() const {
        return resolution_m_ > half_extent_m_ && half_extent_m_ > 0 && hits <= checks;
    }
};
}
