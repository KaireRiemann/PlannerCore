#include "fixture.hpp"
#include <motion_planner/trajectory/energy_hessian.hpp>
#include <iomanip>

namespace checks {

using Joint = motion_planner::trajectory::EnergyHessian<dimension, degree>;
using Variation = Joint::Variation;
using Rows = Joint::Rows;
using Index = Eigen::Index;

/** @brief 以真实提取矩阵重建固定自由控制点下的内点或跳跃，独立于 de Boor 微分。
 * @param curve 取新网格和新夹持边界的轨迹。
 * @param fixed 原网格的控制点快照。
 * @param position 为真返回物理内点，为假返回能量梯度。
 * @return 对应的新网格向量，不改写原轨迹。
 */
Rows frozen(const Trajectory &curve, const Rows &fixed, bool position) {
    const auto &times = curve.durations();
    Rows controls = curve.controls();
    controls.middleRows(derivative, times.size() - 1) = fixed.middleRows(derivative, times.size() - 1);
    Eigen::VectorXd padded = Eigen::VectorXd::Zero(times.size() + 2 * degree);
    padded.segment(degree, times.size()) = times;
    Rows result(times.size() - 1, dimension);
    Trajectory::State previous = Trajectory::State::Zero();
    constexpr double sign = derivative % 2 == 1 ? 2.0 : -2.0;

    // 归一化最高次行换算为物理跳跃，两侧采用各自时长。
    for (Index piece = 0; piece < times.size(); ++piece) {
        motion_planner::trajectory::detail::Extraction<degree> extract;
        extract.build(padded, piece);
        const Trajectory::Coefficients block = extract.map() * controls.middleRows(piece, degree + 1);
        const double factor = sign * std::tgamma(degree + 1.0) / std::pow(times(piece), degree);
        const Trajectory::State current = factor * block.row(degree).transpose();
        if (piece > 0) {
            if (position) {
                result.row(piece - 1) = block.row(0);
            } else {
                result.row(piece - 1) = (previous - current).transpose();
            }
        }
        previous = current;
    }
    return result;
}

/** @brief 检查 U、K、转置、联合 Hessian 的分块差分与对称性。
 * @param pieces 真实段数。
 * @param mesh 网格类型。
 * @param label 输出标签。
 * @param timing 是否额外进行多轮耗时统计。
 */
void compare(int pieces, Mesh mesh, const char *label, bool timing) {
    const auto data = sample(pieces, mesh);
    const auto other = sample(pieces, mesh, base_seed + 1);
    const Variation direction{other.points, data.times_s.cwiseProduct(other.direct)};
    const Variation probe{data.points, data.times_s.cwiseProduct(data.direct)};
    Trajectory curve;
    curve.generate(data.points, data.head, data.tail, data.times_s);
    Joint joint;
    joint.assemble(curve);
    const auto product = joint.apply(direction);
    const auto dual = joint.apply(probe);
    const double left = product.points.cwiseProduct(probe.points).sum() + product.durations.dot(probe.durations);
    const double right = dual.points.cwiseProduct(direction.points).sum() + dual.durations.dot(direction.durations);
    const double symmetry = std::abs(left - right) / std::max({1.0, std::abs(left), std::abs(right)});

    // 同一对扰动分别冻结控制点和插值点，二者的时间雅可比不能混用。
    constexpr double step = 1e-5;
    Trajectory positive;
    Trajectory negative;
    positive.generate(data.points + step * direction.points, data.head, data.tail, data.times_s + step * direction.durations);
    negative.generate(data.points - step * direction.points, data.head, data.tail, data.times_s - step * direction.durations);
    Gradient plus;
    Gradient minus;
    minimumEnergy(positive, plus);
    minimumEnergy(negative, minus);
    const double spatial = error(product.points, (plus.points - minus.points) / (2.0 * step));
    const double temporal = error(product.durations, (plus.durations - minus.durations) / (2.0 * step));
    const auto sensitivity = [&](bool position) {
        const Rows expected = (frozen(positive, curve.controls(), position)
            - frozen(negative, curve.controls(), position)) / (2.0 * step);
        return error(joint.multiply(direction.durations, position, !position), expected);
    };
    const double interpolation = sensitivity(true);
    const double jump = sensitivity(false);
    const double forward = joint.multiply(direction.durations, 1.0, 1.0).cwiseProduct(probe.points).sum();
    const double backward = joint.transpose(probe.points, 1.0, 1.0).dot(direction.durations);
    const double adjoint = std::abs(forward - backward) / std::max({1.0, std::abs(forward), std::abs(backward)});

    // 压力样本同时放大数值差分消去和长短段插值误差，单独给出界限。
    std::cout << degree << ',' << pieces << ',' << label << ',' << interpolation << ',' << jump
              << ',' << spatial << ',' << temporal << ',' << symmetry << ',' << adjoint;
    if (timing) {
        constexpr int batch = 512;
        const int repeats = std::max(2, batch / pieces);
        Joint local;
        std::cout << ',' << measure(repeats, [&]() {
            local.linearize(curve);
            return curve.durations().sum();
        }) << ',' << measure(repeats, [&]() {
            joint.assemble(curve);
            return curve.durations().sum();
        }) << ',' << measure(repeats, [&]() { return joint.apply(direction).durations.sum(); });
    }
    std::cout << std::endl;
    constexpr double tolerance = 2e-7;
    require("U", interpolation, tolerance);
    require("K", jump, tolerance);
    require("spatial", spatial, tolerance);
    require("temporal", temporal, tolerance);
    require("symmetry", symmetry, 1e-9);
    require("adjoint", adjoint, 1e-10);
}

/** @brief 固定总时长，将全局单段最优轨迹精确拆分，验证重参数化零方向和快照隔离。 */
void contracts() {
    constexpr Index pieces = 6;
    auto data = sample(pieces, Mesh::Varied);
    Trajectory single;
    const double total_s = data.times_s.sum();
    single.generate(Rows(0, dimension), data.head, data.tail, Eigen::VectorXd::Constant(1, total_s));
    Variation direction{data.points, data.direct};
    direction.durations.array() -= data.direct.mean();
    double elapsed_s = 0.0;
    double change_s = 0.0;
    for (Index piece = 0; piece < pieces - 1; ++piece) {
        elapsed_s += data.times_s(piece);
        change_s += direction.durations(piece);
        const double phase = elapsed_s / total_s;
        data.points.row(piece) = single.evaluate(0, phase).transpose();
        direction.points.row(piece) = change_s * single.evaluate(0, phase, 1).transpose();
    }
    Trajectory curve;
    curve.generate(data.points, data.head, data.tail, data.times_s);
    Joint joint;
    joint.assemble(curve);
    curve.generate(data.points, data.head, data.tail, 2.0 * data.times_s);
    const auto result = joint.apply(direction);
    const Variation pure{Rows::Zero(pieces - 1, dimension), direction.durations};
    const auto fixed = joint.apply(pure);
    const double scale = std::max(1.0, fixed.points.norm() + fixed.durations.norm());
    require("repartition", (result.points.norm() + result.durations.norm()) / scale, 1e-9);

    // 轻量模式不能复用旧的完整因子，维度不一致时须显式拒绝。
    joint.linearize(curve);
    try {
        joint.apply(direction);
        throw std::logic_error("invalid joint snapshot");
    } catch (const std::invalid_argument &) {
        // 预期拒绝。
    }
    try {
        joint.multiply(Eigen::VectorXd::Zero(pieces - 1), 1.0, 0.0);
        throw std::logic_error("invalid tangent shape");
    } catch (const std::invalid_argument &) {
        return;
    }
}

}  // namespace checks

/** @brief 执行联合 Hessian 解析微分回归或扩展计时。
 * @param argc 命令行参数数目。
 * @param argv 程序借用的非空参数表，直到退出有效。
 * @return 通过返回零，数值失败或参数非法返回非零。
 */
int main(int argc, char **argv) {
    using namespace checks;
    enum Argument { Program, Flag, Count };
    const bool timing = argc == Count && std::string(argv[Flag]) == "--timing";
    if (!timing && argc != Flag) {
        return 2;
    }
    std::cout << std::setprecision(12) << "degree,pieces,mesh,U,K,spatial,temporal,symmetry,adjoint";
    if (timing) {
        std::cout << ",local_us,full_us,product_us";
    }
    std::cout << '\n';
    try {
        contracts();
        for (int pieces : {1, 2, 3, 4, 5, 8, 13, 16, 32, 64, 128, 256, 512, 1024}) {
            if (!timing && pieces > 128) {
                break;
            }
            compare(pieces, Mesh::Uniform, "uniform", timing);
            compare(pieces, Mesh::Varied, "varied", timing);
            compare(pieces, Mesh::Stress, "stress", timing);
        }
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
