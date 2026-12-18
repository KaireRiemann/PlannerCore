#pragma once
#include "rolling_buffer.hpp"
namespace mapping {
// 世界坐标射线，裁剪端点只产生 miss。要求窗口覆盖传感器原点。
void raycast(RollingBuffer& buffer,const Config& cfg,Point origin,Point end,Stats& stats);
// 仅用于同原点、2:1 对齐且细窗严格由完整父格组成的双层。
void raycastHierarchical(RollingBuffer& coarse,RollingBuffer& fine,const Config& cfg,
                         Point origin,Point end,Stats& stats,Stats& near);
bool simdAvailable();
// 仅由 castScan 在 CPU 特性和批大小检查后调用。
void castSimd(RollingBuffer& coarse,RollingBuffer& fine,const Config& cfg,Point origin,
              const std::vector<Point>& cloud,Stats& stats,Stats& near);
void castScan(RollingBuffer& coarse,RollingBuffer& fine,const Config& cfg,Point origin,
              const std::vector<Point>& cloud,Stats& stats,Stats& near);
} // namespace mapping
