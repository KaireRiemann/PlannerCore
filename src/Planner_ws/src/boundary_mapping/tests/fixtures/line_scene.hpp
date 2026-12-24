#pragma once

#include <boundary_mapping/map_sample.hpp>

namespace mapping::fixtures {

/** @brief 以一米格和同一条射线构造只读规划快照。
 * @param stamp_ns 模拟扫描结束时刻（纳秒），须为正。
 * @param hit 是否在自由通道中段插入同帧命中。
 * @return 独立持有的快照，外部不接触写地图的私有类型。
 */
planning::MapSample lineScene(std::uint64_t stamp_ns, bool hit);

}  // namespace mapping::fixtures
