#pragma once
#include "core/solve.hpp"

namespace forest {
/** @brief 计算位置单边罚的局部空间 Hessian，供谱投影与差分核对。
 * @param field 冻结的可微场。
 * @param point_m 世界系采样点（米）。
 * @param loss 使用原始位置罚重的软策略。
 * @param metric 仅外积或含完整场曲率。
 * @return 未乘求积测度的三维对称矩阵，求场失败抛异常。
 */
Eigen::Matrix3d spatialCurvature(const Field &field, const opt::Vector &point_m,
                                 const opt::Policy &loss, Metric metric);

/** 串行使用原 Jump 耦合逆度量，对激活区域施加谱截断的低秩更新。 */
class FieldInverse {
    const Problem &hard_;
    const opt::Coordinates &coordinates_;
    Field field_;
    Metric metric_;
    Trial &trial_;
    opt::Policy loss_;
    opt::EnergyInverse<degree> energy_;
    Problem::Curve adjoint_;

    /** @brief 固定采样相位，把一个空间特征方向拉回时长与内点，含坐标雅可比。
     * @param piece 当前采样所在段。
     * @param phase 归一化相位。
     * @param axis 世界系单位特征方向。
     * @param diagonal 物理变量对无量纲决策的对角导数。
     * @return 无量纲决策向量上的载荷。
     */
    opt::Decision pullback(opt::Index piece, double phase, const opt::Vector &axis,
                           const opt::Decision &diagonal);

    /** @brief 生成最深激活点的位置正曲率修正，数值异常交回耦合度量。
     * @param step 与当前曲线同一接受点。
     * @param state 当前物理变量。
     * @param sample 位置罚项最活跃的采样。
     * @param base 原始耦合逆作用。
     * @return 完整修正或无正曲率时为空，失败抛异常。
     */
    std::optional<opt::Decision> correct(const opt::Solution &step, const opt::Variables &state,
                                         const opt::Sample &sample, const opt::Decision &base);

    /** @brief 将多个空间正主方向联合拉回时空决策，按共享能量分解作 Woodbury 校正。
     * @param step 当前已接受的无量纲步。
     * @param state 同步的米制内点和时长。
     * @param active 每段每个激活区间的最深样本。
     * @param base 原始耦合逆作用。
     * @return 有效的联合修正，无正方向时为空，数值失败抛异常。
     */
    std::optional<opt::Decision> multiple(const opt::Solution &step, const opt::Variables &state,
                                          const ActiveSet &active, const opt::Decision &base);

public:
    /** @brief 冻结每次求解的混合度量及软限。
     * @param hard 硬问题，借用至求解结束。
     * @param soft 收紧策略，位置权重从硬问题恢复。
     * @param coordinates 冻结缩放，借用至求解结束。
     * @param field 同一场快照。
     * @param metric 显式曲率方案。
     * @param[in,out] trial 当前求解统计，寿命覆盖本实例。
     */
    FieldInverse(const Problem &hard, const opt::Policy &soft, const opt::Coordinates &coordinates,
                 Field field, Metric metric, Trial &trial);

    /** @brief 在 L-BFGS 两轮递推间作用于当前无量纲方向。
     * @param curve 已接受轨迹。
     * @param state 同步的世界系内点及秒制时长。
     * @param active 与当前步同步的激活区域及最深点。
     * @param step 已接受的求解状态。
     * @param input 首轮递推载荷。
     * @return 正功方向，耦合度量失效时为空并由原框架回退。
     */
    std::optional<opt::Decision> apply(const Problem::Curve &curve, const opt::Variables &state,
                                       const ActiveSet &active, const opt::Solution &step,
                                       const opt::Decision &input);
};
}
