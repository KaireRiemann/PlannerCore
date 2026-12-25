#pragma once

#include "optimization/parameterization/coordinates.hpp"
#include <memory>

namespace motion_planner::optimization::comparison {

using Request = Problem<BACKEND_DEGREE>;
using Blocks = Request::Curve::Blocks;

class Reference {
    struct Impl;
    std::unique_ptr<Impl> data_;

public:
    /** @brief 建立独立的 real_planner 原版管理器和 MINCO。
     * @param problem 已校验且只启用双方共有的 PVAJ、能量、时间项。
     */
    explicit Reference(const Request &problem);

    /** @brief 在原版类型完整的翻译单元释放管理器及其所有借用数据。 */
    ~Reference();

    /** @brief 对原版物理决策执行一次完整求值与反向传播。
     * @param physical 前 M 项为秒数，余下为逐点世界系 xyz。
     * @param[out] gradient 独立的同序物理梯度。
     * @return 原版标量代价，调用不可重入。
     */
    double evaluate(const Decision &physical, Decision &gradient);

    /** @brief 读取原版状态快照使用的能量与七个约束槽。
     * @return 最近一次完整评价的日志副本，供原版快速停止判据使用。
     */
    Decision penaltyLog() const;

    /** @brief 导出最后一次成功评价的归一化多项式。
     * @return 各段按幂次升序的独立系数副本。
     */
    Blocks coefficients() const;
};

}  // namespace motion_planner::optimization::comparison
