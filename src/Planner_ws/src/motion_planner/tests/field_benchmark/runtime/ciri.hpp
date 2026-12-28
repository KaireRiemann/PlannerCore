#pragma once
#include "runtime/experiment.hpp"

namespace forest {
/** @brief 仅在对照模式从固定折线逐弦膨胀，单侧失败不影响其他求解。
 * @param map 本轮地图。
 * @param body 原始机体尺寸与证据时刻。
 * @param guide 公共搜索结果，单位米。
 * @param[in,out] scene 对照组构造结果及毫秒计时。
 */
void addControl(const nav::MapView &map, const nav::Query &body, const Guide &guide, Scene &scene);
}
