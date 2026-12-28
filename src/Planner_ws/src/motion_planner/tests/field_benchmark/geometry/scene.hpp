#pragma once
#include "geometry/field.hpp"
#include <DiffCorridor.hpp>
#include <set>

namespace forest {
using RiskSet = std::set<std::array<double, nav::Position::RowsAtCompileTime>>;

/** @brief 从简化引导取得受限生成范围，避免将未枚举的体素当作自由空间。
 * @param map 当前窗口。
 * @param query 世界系机体包络和证据时刻。
 * @param guide_m 已验证折线（米）。
 * @return 与本帧中心工作区裁剪后的闭盒，非法输入抛异常。
 */
nav::Box nativeDomain(const nav::MapView &map, const nav::Query &query, const nav::Path &guide_m);

/** @brief 枚举可能影响闭盒的全部风险格，包括未知和过期观测。
 * @param map 单层冻结地图。
 * @param query 米制机体尺寸与证据时刻。
 * @param domain 机体中心合法区域，须位于本次观测窗口。
 * @return 世界格心（米）组成的有序集合。
 */
RiskSet captureRisks(const nav::MapView &map, const nav::Query &query, const nav::Box &domain);

/** @brief 按机体尺寸将世界格心转为风险实体索引。
 * @param map 当前单层地图。
 * @param query 物理机体包络。
 * @param risks 整图或差异集的格心（米）。
 * @return 自持有的不可变障碍地图，构造失败抛异常。
 */
DiffCorridor::ObstacleMap obstaclesFor(const nav::MapView &map, const nav::Query &query,
                                       const RiskSet &risks);

/** @brief 读取静态和增量场共用的生成策略，风险格已按立方体膨胀一次。
 * @return 以米为单位的生成参数。
 */
DiffCorridor::GenerationOptions nativeOptions();
}
