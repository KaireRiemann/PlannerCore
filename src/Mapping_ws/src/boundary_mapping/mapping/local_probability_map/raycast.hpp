#pragma once
#include "rolling_buffer.hpp"
namespace mapping {
// 世界坐标射线，裁剪端点只产生 miss。要求窗口覆盖传感器原点。
void raycast(RollingBuffer& buffer,const Config& cfg,Point origin,Point end,Stats& stats);
// 仅用于同原点、2:1 对齐且细窗严格由完整父格组成的双层。
void raycastHierarchical(RollingBuffer& coarse,RollingBuffer& fine,const Config& cfg,
                         Point origin,Point end,Stats& stats,Stats& near);
bool simdAvailable();
/** @brief 调度固定或补位向量内核。仅由 castScan 在硬件和容量校验通过后调用。
 * @param[in,out] coarse 当前扫描独占的粗层缓冲区。
 * @param[in,out] fine 同一时间戳的细层缓冲区，格宽为粗层的一半。
 * @param config 已解析的帧内配置；关闭 SIMD 的构建直接调用此接口将抛出逻辑错误。
 * @param sensor_m 世界坐标系原点（米），须在两层窗口内。
 * @param cloud 同一采样时刻的世界系端点（米），借用至函数返回。
 * @param[in,out] stats 粗层与通道调度统计。
 * @param[in,out] near 细层计数器。
 */
void castSimd(RollingBuffer &coarse, RollingBuffer &fine, const Config &config, Point sensor_m,
              const std::vector<Point> &cloud, Stats &stats, Stats &near);
void castScan(RollingBuffer& coarse,RollingBuffer& fine,const Config& cfg,Point origin,
              const std::vector<Point>& cloud,Stats& stats,Stats& near);
} // namespace mapping
