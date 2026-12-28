#include "geometry/inscribed_ellipsoid.hpp"
#include <Eigen/Cholesky>

namespace mapping::planning::ciri {
namespace {
// 变量顺序是中心与下三角矩阵的各行。正对角消除球坐标旋转不唯一性。
enum Variable { CenterX, CenterY, CenterZ, Lxx, Lyx, Lyy, Lzx, Lzy, Lzz, Count };
using Parameters = Eigen::Matrix<double, Count, 1>;
using Curvature = Eigen::Matrix<double, Count, Count>;
constexpr int dimensions = Position::RowsAtCompileTime;

/** @brief 将求解变量还原为单位球的世界系变换。
 * @param values 九个实数，长度单位米。
 * @return 独立下三角形状与中心。
 */
Ellipsoid decode(const Parameters &values) {
    Ellipsoid result;
    result.center_m = values.head<dimensions>();
    result.shape_m << values(Lxx), 0, 0,
                      values(Lyx), values(Lyy), 0,
                      values(Lzx), values(Lzy), values(Lzz);
    return result;
}

/** @brief 计算负对数体积和各面二阶锥障碍，严格可行域外拒绝评价。
 * @param values 中心和下三角矩阵，单位米。
 * @param planes 世界系外法向平面，含局部边界。
 * @param weight 障碍系数，正数。
 * @param[out] gradient 一阶偏导。
 * @param[out] hessian 对称正定牛顿矩阵。
 * @return 严格可行时返回目标，否则为空。
 */
std::optional<double> evaluate(const Parameters &values, const std::vector<Facet> &planes,
                               double weight, Parameters &gradient, Curvature &hessian) {
    const auto shape = decode(values);
    if (!shape.isValid()) {
        return std::nullopt;
    }
    gradient.setZero();
    hessian.setZero();
    double cost = 0;
    for (const auto diagonal : {Lxx, Lyy, Lzz}) {
        cost -= std::log(values(diagonal));
        gradient(diagonal) = -1 / values(diagonal);
        hessian(diagonal, diagonal) = gradient(diagonal) * gradient(diagonal);
    }

    // 内接条件为 d = b - n·c > |L^T n|，对 d² - |L^T n|² 直接求导。
    for (const auto &plane : planes) {
        const auto &normal = plane.normal;
        const double distance_m = plane.limit_m - normal.dot(shape.center_m);
        const Position support = shape.shape_m.transpose() * normal;
        const double slack = distance_m * distance_m - support.squaredNorm();
        if (!(distance_m > 0 && slack > 0)) {
            return std::nullopt;
        }
        Eigen::Matrix<double, dimensions, Count> jacobian =
            Eigen::Matrix<double, dimensions, Count>::Zero();
        jacobian(CenterX, Lxx) = normal.x();
        jacobian(CenterX, Lyx) = normal.y();
        jacobian(CenterY, Lyy) = normal.y();
        jacobian(CenterX, Lzx) = normal.z();
        jacobian(CenterY, Lzy) = normal.z();
        jacobian(CenterZ, Lzz) = normal.z();
        Parameters axis = Parameters::Zero();
        axis.head<dimensions>() = normal;
        const Parameters slope = (2 / slack) * (distance_m * axis + jacobian.transpose() * support);
        cost -= weight * std::log(slack);
        gradient += weight * slope;
        hessian.noalias() += weight * (slope * slope.transpose() +
            (2 / slack) * (jacobian.transpose() * jacobian - axis * axis.transpose()));
    }
    return cost;
}
}  // namespace

std::optional<Ellipsoid> maximizeVolume(const Polytope &region, const Position &interior_m) {
    auto planes = region.cuts;
    for (int axis = 0; axis < dimensions; ++axis) {
        planes.push_back({Position::Unit(axis), region.bounds.upper_m(axis)});
        planes.push_back({-Position::Unit(axis), -region.bounds.lower_m(axis)});
    }
    double radius_m = std::numeric_limits<double>::infinity();
    for (const auto &plane : planes) {
        radius_m = std::min(radius_m, plane.limit_m - plane.normal.dot(interior_m));
    }
    if (!(radius_m > 0 && std::isfinite(radius_m))) {
        return std::nullopt;
    }

    // 从半径减半的严格内接球起步，逐级降低障碍系数，固定每次通道生成的算力上限。
    Parameters values = Parameters::Zero();
    values.head<dimensions>() = interior_m;
    for (const auto diagonal : {Lxx, Lyy, Lzz}) {
        values(diagonal) = radius_m / 2;
    }
    constexpr int newton_steps = 8;
    constexpr double minimum_step = 1.0 / 1024;
    constexpr double decrement_tolerance = 1e-7;
    constexpr std::array<double, 3> weights{0.2, 0.03, 0.003};
    for (const double weight : weights) {
        for (int step = 0; step < newton_steps; ++step) {
            Parameters gradient;
            Curvature hessian;
            const auto cost = evaluate(values, planes, weight, gradient, hessian);
            if (!cost || !hessian.allFinite()) {
                return std::nullopt;
            }
            const Parameters direction = hessian.ldlt().solve(-gradient);
            if (!direction.allFinite() || -direction.dot(gradient) < decrement_tolerance) {
                break;
            }

            // 回溯只接受严格可行的下降点，失败时保留上一次内接椭球。
            bool accepted = false;
            for (double scale = 1; scale >= minimum_step; scale /= 2) {
                const Parameters trial = values + scale * direction;
                const auto next = evaluate(trial, planes, weight, gradient, hessian);
                if (next && *next < *cost) {
                    values = trial;
                    accepted = true;
                    break;
                }
            }
            if (!accepted) {
                break;
            }
        }
    }
    return decode(values);
}

}  // namespace mapping::planning::ciri
