#pragma once
#include "local_probability_map/rolling_buffer.hpp"

namespace mapping {
/** @brief 解析 ROS 或回放入口提供的分层更新模式。无外部状态，可重入。
 * @param name 小写模式名，字符串仅在调用期间借用。
 * @return 对应的内存枚举，未知名称抛出 std::invalid_argument。
 */
inline RayUpdates parseRayUpdates(const std::string &name) {
    if (name == "direct") {
        return RayUpdates::Direct;
    }
    if (name == "block") {
        return RayUpdates::Block;
    }
    if (name == "saturated") {
        return RayUpdates::Saturated;
    }
    if (name == "sorted") {
        return RayUpdates::Sorted;
    }
    if (name == "simd") {
        return RayUpdates::Simd;
    }
    if (name == "simd_refill") {
        return RayUpdates::SimdRefill;
    }
    throw std::invalid_argument("ray_updates must be direct, block, saturated, sorted, simd or simd_refill");
}
} // namespace mapping
