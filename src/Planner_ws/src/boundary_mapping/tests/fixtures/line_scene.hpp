#pragma once

#include <boundary_mapping/map_sample.hpp>

namespace mapping::fixtures {

/** @brief 以一米格和同一条射线构造只读规划快照。
 * @param stamp_ns 模拟扫描结束时刻（纳秒），须为正。
 * @param hit 是否在自由通道中段插入同帧命中。
 * @return 独立持有的快照，外部不接触写地图的私有类型。
 */
planning::MapSample lineScene(std::uint64_t stamp_ns, bool hit);

/** @brief 构造两层厚的空闲平面，在世界格 (3,0,0) 添加一个单帧障碍。
 * @param first_ns 首帧 ROS 时间（纳秒），须为正且距最大时戳至少十纳秒。
 * @param both_sides 额外开放上方一行，让机体也能从障碍上侧绕行。
 * @return 最后一帧不可变快照，独立于临时建图器。
 */
planning::MapView detourScene(std::uint64_t first_ns, bool both_sides = false);

}  // namespace mapping::fixtures
