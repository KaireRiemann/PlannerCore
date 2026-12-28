#pragma once
#include "core/solve.hpp"
#include <ostream>

namespace forest {
/** @brief 原图连续扫掠并二分额外可证半边长（米）。
 * @param map 同帧冻结地图。
 * @param query 世界系机体和证据时刻。
 * @param curve 当前完整七次曲线。
 * @return 额外半边长下界，原机体无证则为空。
 */
std::optional<double> sweptMargin(const nav::MapView &map, const nav::Query &query,
                                  const Problem::Curve &curve);

/** @brief 用原始地图独立复核候选并写入质量指标，失败时仅写状态与空列。
 * @param stream 已打开的 CSV 输出流。
 * @param trial 单次求解记录。
 * @param bound 原始分段绑定问题，提供相同物理边界与对照平面。
 * @param map 本次冻结地图。
 * @param query 原始证据时间与机体半边长（米）。
 */
void writeQuality(std::ostream &stream, const Trial &trial, const Problem &bound,
                  const nav::MapView &map, const nav::Query &query);
}
