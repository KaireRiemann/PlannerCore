#pragma once
#include "core/solve.hpp"

namespace forest {
/** @brief 求解对正定逆算子的一组低秩校正，中间系统按对称形式分解。
 * @param loads 无量纲决策上的加权载荷列 U。
 * @param responses 用同一个正定逆 P 得到的响应 PU。
 * @param base 首轮方向经 P 的结果。
 * @return 修正后的决策方向，维度、数值或分解异常抛异常。
 */
opt::Decision woodbury(const Eigen::MatrixXd &loads, const Eigen::MatrixXd &responses,
                       const opt::Decision &base);
}
