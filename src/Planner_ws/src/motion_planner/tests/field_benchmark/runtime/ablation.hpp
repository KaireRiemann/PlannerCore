#pragma once
#include "core/solve.hpp"
#include <string>

namespace forest {
/** @brief 对第一阶段固定引导做认证、曲率与几何生成消融，写出逐轮 CSV。
 * @param map 同一个静态世界系快照。
 * @param body 机体物理半边长及证据时刻。
 * @param route 含原 CIRI 凸域的对照路线。
 * @param prefix 原始帧、射线和路径标识列。
 * @param offset 轮换顺序的初始偏移。
 */
void ablate(const nav::MapView &map, const nav::Query &body, const nav::Route &route,
            const std::string &prefix, int offset);
}
