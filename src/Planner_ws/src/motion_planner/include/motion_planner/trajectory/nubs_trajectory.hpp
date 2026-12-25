#pragma once

#include "detail/block_thomas.hpp"
#include "detail/boundary.hpp"
#include "detail/extraction.hpp"
#include "detail/interface_motion.hpp"

#include <cmath>
#include <stdexcept>
#include <vector>

namespace motion_planner::trajectory {

/** @brief 最小 s 阶导数平方积分的夹持非均匀 B 样条，简单内结点处连续至 Degree−1 阶。
 * 每个实例独占分解与伴随工作区；生成和反传需串行，生成后可并发只读采样。
 * 次数 Degree=2s−1，两端均固定零至 s−1 阶物理导数。所有空间量使用调用方的同一参考系。
 */
template<int Dim, int Degree>
class NUBSTrajectory {
    static_assert(Dim > 0, "NUBS requires a positive dimension");
    static_assert(Degree > 0 && Degree % 2 == 1, "NUBS requires a positive odd degree");

public:
    static constexpr int derivative_order = (Degree + 1) / 2;

private:
    using Index = Eigen::Index;
    // 能量算子复制本次网格的插值因子与局部提取行，不向调用方暴露可变工作区。
    template<int, int>
    friend class SpatialHessian;
    template<int, int>
    friend class EnergyHessian;
    using Extraction = detail::Extraction<Degree>;
    static constexpr int order = Degree + 1;
    static constexpr int storage = Dim == 1 ? Eigen::ColMajor : Eigen::RowMajor;
    // 两端各消去 s 个控制点，上下半带宽均为 s−1。一次插值以单行单位块处理。
    static constexpr int width = derivative_order == 1 ? 1 : derivative_order - 1;

public:
    using Rows = Eigen::Matrix<double, Eigen::Dynamic, Dim, storage>;
    using Endpoint = Eigen::Matrix<double, Dim, derivative_order>;
    using Coefficients = Eigen::Matrix<double, order, Dim>;
    using Blocks = std::vector<Coefficients>;
    using State = Eigen::Matrix<double, Dim, 1>;

    struct Gradient {
        Rows points;
        Endpoint head = Endpoint::Zero();
        Endpoint tail = Endpoint::Zero();
        Eigen::VectorXd durations;

        /** @brief 检查输出形状及全部偏导数值。
         * @return 至少一段、内点数匹配且无非有限数时为真。
         */
        bool isValid() const {
            return durations.size() == points.rows() + 1 && points.allFinite()
                && head.allFinite() && tail.allFinite() && durations.allFinite();
        }
    };

    /** @brief 生成轨迹，时间网格相同或同段数等距时复用提取矩阵和分解。
     * @param points (M−1)×Dim 内点，每行为一个位置。
     * @param head Dim×derivative_order 起点物理导数，列依次为位置、速度等。
     * @param tail Dim×derivative_order 终点物理导数，与起点同单位。
     * @param durations_s M 个正段时长（秒），累加后须有限且严格递增。
     * @throws std::invalid_argument 形状或数据非法；数值分解或提取失败抛 runtime_error。
     * 每次调用均使之前的视图失效，失败后不可读取旧轨迹。
     */
    void generate(const Eigen::Ref<const Eigen::MatrixXd> &points,
                  const Eigen::Ref<const Eigen::MatrixXd> &head,
                  const Eigen::Ref<const Eigen::MatrixXd> &tail,
                  const Eigen::VectorXd &durations_s) {
        // 在改变工作区前判定网格是否可以复用。失败后禁止复用半成品。
        const bool was_ready = ready_;
        ready_ = false;
        validate(points, head, tail, durations_s);
        const Index pieces = durations_s.size();
        const bool uniform = (durations_s.array() == durations_s(0)).all();
        const bool reuse = was_ready && times_s_.size() == pieces
                         && ((uniform && uniform_) || times_s_ == durations_s);

        // 等距网格按一秒建表，边界和物理导数始终使用真实时长。
        uniform_ = uniform;
        times_s_ = durations_s;
        padded_s_.setZero(pieces + 2 * Degree);
        auto segment = padded_s_.segment(Degree, pieces);
        segment = times_s_;
        if (!reuse) {
            if (uniform_) {
                segment.setOnes();
            }
            assemble();
            if (uniform_) {
                segment = times_s_;
            }
        }

        // 消除端点后解内点，再提取归一化多项式供采样和反传。
        controls_.resize(pieces + Degree, Dim);
        // 保留指定的物理边界，时间微分时不能把夹持控制点误当作常量。
        head_ = head;
        tail_ = tail;
        start_.apply(head_, padded_s_, controls_);
        end_.apply(tail_, padded_s_, controls_);
        interpolate(points);
        ready_ = true;
    }

    /** @brief 读取当前独立内部方程数。
     * @return 生成成功后为 M−1，未生成时抛 logic_error。
     */
    Index reducedRows() const {
        ensureReady();
        return times_s_.size() - 1;
    }

    /** @brief 读取按行存放的 M+Degree 个控制点。
     * @return 借用至下一次生成或析构，未生成时抛 logic_error。
     */
    const Rows &controls() const {
        ensureReady();
        return controls_;
    }

    /** @brief 读取各段物理时长。
     * @return 单位秒，借用至下一次生成或析构，未生成时抛 logic_error。
     */
    const Eigen::VectorXd &durations() const {
        ensureReady();
        return times_s_;
    }

    /** @brief 读取各段按 u=(t−t_i)/h_i 升幂排列的归一化系数，每列一轴。
     * @return 借用至下一次生成或析构，未生成时抛 logic_error。
     */
    const Blocks &normalizedCoefficients() const {
        ensureReady();
        return coefficients_;
    }

    /** @brief 在指定段内用 Horner 法计算物理时间导数，结点由段号选择左右极限。
     * @param piece 段号，从零开始。
     * @param phase 段内归一化时间，闭区间 [0,1]。
     * @param derivative 导数阶，取零至 Degree。
     * @return 与输入同系的位置或每秒相应次幂的导数；未就绪、越界或溢出抛异常。
     */
    State evaluate(Index piece, double phase, int derivative = 0) const {
        ensureReady();
        if (piece < 0 || piece >= times_s_.size() || !(phase >= 0.0 && phase <= 1.0)
            || derivative < 0 || derivative > Degree) {
            throw std::out_of_range("NUBS: invalid sample");
        }

        // 用下降阶乘逐项换算物理时间，避免对每个幂次分别调用 pow。
        double factor = 1.0;
        for (int index = 0; index < derivative; ++index) {
            factor *= (Degree - index) / times_s_(piece);
        }
        State value = State::Zero();
        for (int power = Degree; power >= derivative; --power) {
            value = phase * value + factor * coefficients_[piece].row(power).transpose();
            if (power > derivative) {
                factor *= double(power - derivative) / power;
            }
        }
        if (!value.allFinite()) {
            throw std::runtime_error("NUBS: non-finite sample");
        }
        return value;
    }

    /** @brief 在固定归一化采样时刻累加状态代价的偏导，随后统一调用 backward。
     * @param piece 从零开始的段号。
     * @param phase 段内归一化时间，闭区间 [0,1]，对时长求导时保持固定。
     * @param derivative 物理时间导数阶，取零至 Degree。
     * @param seed 对该阶状态的偏导，与轨迹同系，求积权重由调用方计入。
     * @param[in,out] partials 各段归一化系数偏导，初次使用前须清零。
     * @param[in,out] direct 各段固定系数时的直接偏导，单位为代价每秒，初次使用前须清零。
     * @throws std::logic_error 未就绪、尺寸或采样非法；数值溢出抛 runtime_error。
     */
    void addSampleGradient(Index piece, double phase, int derivative, const State &seed,
                           Blocks &partials, Eigen::VectorXd &direct) const {
        if (!seed.allFinite() || partials.size() != coefficients_.size() || direct.size() != times_s_.size()) {
            throw std::invalid_argument("NUBS: invalid sample seed");
        }
        const State value = evaluate(piece, phase, derivative);
        const double duration_s = times_s_(piece);

        // 首个非零权重是 r!/h^r，之后按 u 和下降阶乘比值递推。
        double factor = 1.0;
        for (int rank = 1; rank <= derivative; ++rank) {
            factor *= rank / duration_s;
        }
        for (int power = derivative; power <= Degree; ++power) {
            partials[piece].row(power) += factor * seed.transpose();
            factor *= phase * (power + 1) / (power + 1 - derivative);
        }

        // 固定 u 和系数时，物理导数对 h 的直接依赖只有 h^(−r)。
        if (derivative > 0) {
            direct(piece) -= derivative * seed.dot(value) / duration_s;
        }
        if (!partials[piece].allFinite() || !std::isfinite(direct(piece))) {
            throw std::runtime_error("NUBS: non-finite sample gradient");
        }
    }

    /** @brief 通过一次转置追赶将任意标量代价对归一化系数的偏导传回全部输入。
     * @param partials 各段系数偏导，与 normalizedCoefficients 同形。
     * @param direct 固定归一化系数时对每个独立段时长的直接偏导，单位为代价每秒。
     * @param[out] gradient 由调用方持有的内点、两端物理导数与独立时长偏导，不得与输入重叠。
     * @throws std::logic_error 未就绪或尺寸不符；非有限结果抛 runtime_error，输出不可用。
     */
    void backward(const Blocks &partials, const Eigen::VectorXd &direct, Gradient &gradient) {
        ensureReady();
        const Index pieces = times_s_.size();
        if (partials.size() != coefficients_.size() || direct.size() != pieces) {
            throw std::invalid_argument("NUBS: incompatible partials");
        }

        // 累加共享控制点偏导，内点区间由 A^T λ = dJ/dC 给出路点梯度。
        local_.resize(pieces);
        adjoint_.setZero(controls_.rows(), Dim);
        for (Index piece = 0; piece < pieces; ++piece) {
            local_[piece].noalias() = maps_[piece].map().transpose() * partials[piece];
            adjoint_.template middleRows<order>(piece) += local_[piece];
        }
        solver_.template solve<true>(adjoint_, derivative_order);
        gradient.points = adjoint_.middleRows(derivative_order, pieces - 1);

        // 消去已知控制点在插值约束中的贡献，再通过端点三角变换的转置。
        for (Index piece = 1; piece < pieces; ++piece) {
            visitBoundary(piece, [&](Index column, double weight) {
                adjoint_.row(column) -= weight * gradient.points.row(piece - 1);
            });
        }
        start_.pullback(adjoint_, gradient.head);
        end_.pullback(adjoint_, gradient.tail);
        propagateTime(partials, direct, gradient);
        if (!gradient.isValid()) {
            throw std::runtime_error("NUBS: non-finite gradient");
        }
    }

private:
    /** @brief 以局部物理时间为参考系，传播各独立段时长对归一化系数的影响。
     * @param partials 各段升幂系数偏导。
     * @param direct 固定系数时的时长偏导，单位为代价每秒。
     * @param[in,out] gradient 已有路点与端点梯度，写入全部段时长偏导。
     */
    void propagateTime(const Blocks &partials, const Eigen::VectorXd &direct, Gradient &gradient) {
        motion_.build(controls_, padded_s_);
        gradient.durations = direct;
        local_.front().template topRows<derivative_order>() -= adjoint_.template topRows<derivative_order>();
        const Index last = times_s_.size() - 1;
        for (Index piece = 0; piece <= last; ++piece) {
            // 固定物理多项式时，归一化系数按 h 的幂次缩放。
            double radial = 0.0;
            for (int power = 1; power <= Degree; ++power) {
                radial += power * partials[piece].row(power).dot(coefficients_[piece].row(power));
            }
            gradient.durations(piece) += radial / times_s_(piece);
            if (piece == last) {
                break;
            }

            // 扣除共享窗口运动的贡献，再把伴随量通过界面传给下一段。
            const auto &velocity = motion_.at(piece);
            const auto &weights = maps_[piece + 1].map();
            double correction = 0.0;
            for (int offset = 0; offset < Degree; ++offset) {
                const auto shared = local_[piece].row(offset + 1);
                correction += shared.dot(velocity.row(offset));
                local_[piece + 1].row(offset) += shared - weights(0, offset) * gradient.points.row(piece);
            }
            gradient.durations(piece) -= correction;
        }

        // 固定终端状态时，移动尾结点带来负的下一阶物理导数。
        for (int rank = 0; rank < derivative_order; ++rank) {
            gradient.durations(last) -= gradient.tail.col(rank).dot(evaluate(last, 1.0, rank + 1));
        }
    }

    /** @brief 拦截不匹配或不可表示的网格，避免构造零宽窗口。
     * @param points 内点位置。
     * @param head 起点物理导数。
     * @param tail 终点物理导数。
     * @param times_s 候选段时长（秒）。
     * @throws std::invalid_argument 输入不满足生成契约。
     */
    static void validate(const Eigen::Ref<const Eigen::MatrixXd> &points,
                         const Eigen::Ref<const Eigen::MatrixXd> &head,
                         const Eigen::Ref<const Eigen::MatrixXd> &tail,
                         const Eigen::VectorXd &times_s) {
        if (times_s.size() < 1 || points.rows() != times_s.size() - 1 || points.cols() != Dim
            || head.rows() != Dim || head.cols() != derivative_order
            || tail.rows() != Dim || tail.cols() != derivative_order
            || !points.allFinite() || !head.allFinite() || !tail.allFinite()) {
            throw std::invalid_argument("NUBS: invalid input states");
        }

        // 拒绝正数累加后时间不再推进的网格，以及倒数上溢的极短段。
        double total_s = 0.0;
        for (Index piece = 0; piece < times_s.size(); ++piece) {
            const double next_s = total_s + times_s(piece);
            if (!(next_s > total_s) || !std::isfinite(next_s) || !std::isfinite(1.0 / times_s(piece))) {
                throw std::invalid_argument("NUBS: invalid durations");
            }
            total_s = next_s;
        }
    }

    /** @brief 从各段左端点的权重组装内部带阵，分解失败时向上传递异常。 */
    void assemble() {
        const Index pieces = times_s_.size();
        maps_.resize(pieces);
        solver_.reset(pieces - 1);
        for (Index piece = 0; piece < pieces; ++piece) {
            maps_[piece].build(padded_s_, piece);
            if (piece > 0) {
                const auto band = maps_[piece].map().row(0).template head<Degree>();
                solver_.setRow(piece - 1, piece - derivative_order, band);
            }
        }
        solver_.factor();
    }

    /** @brief 遍历当前插值行中已消元的端点控制列，两端窗口在短轨迹上仍互不重叠。
     * @param piece 从一开始的内结点对应右段编号。
     * @param visit 同步接收控制行号和无量纲权重，不保留回调。
     */
    template<class Visitor>
    void visitBoundary(Index piece, Visitor visit) const {
        const auto &weights = maps_[piece].map();
        for (Index column = piece; column < derivative_order; ++column) {
            visit(column, weights(0, column - piece));
        }
        const Index tail_start = derivative_order + times_s_.size() - 1;
        for (Index column = tail_start; column < piece + Degree; ++column) {
            visit(column, weights(0, column - piece));
        }
    }

    /** @brief 在已填好两端控制点的工作区内完成插值和系数转换。
     * @param points 每行一个内部位置，已通过输入校验。
     * @throws std::runtime_error 系数无法用有限浮点数表示。
     */
    void interpolate(const Eigen::Ref<const Eigen::MatrixXd> &points) {
        // 消除两端已知控制点；单段时没有内部行。
        const Index pieces = times_s_.size();
        controls_.middleRows(derivative_order, pieces - 1) = points;
        for (Index piece = 1; piece < pieces; ++piece) {
            visitBoundary(piece, [&](Index column, double weight) {
                controls_.row(derivative_order + piece - 1) -= weight * controls_.row(column);
            });
        }
        solver_.template solve<false>(controls_, derivative_order);

        // 各段局部支撑恰好覆盖 order 个控制点。
        coefficients_.resize(pieces);
        for (Index piece = 0; piece < pieces; ++piece) {
            coefficients_[piece].noalias() = maps_[piece].map() * controls_.template middleRows<order>(piece);
            if (!coefficients_[piece].allFinite()) {
                throw std::runtime_error("NUBS: non-finite polynomial");
            }
        }
    }

    /** @brief 拒绝在尚未生成或上次生成失败后读取缓存。
     * @throws std::logic_error 当前没有有效轨迹。
     */
    void ensureReady() const {
        if (!ready_) {
            throw std::logic_error("NUBS: generate first");
        }
    }

    bool ready_ = false;
    bool uniform_ = false;
    Eigen::VectorXd times_s_;
    Eigen::VectorXd padded_s_;
    Blocks local_;
    detail::InterfaceMotion<Dim, Degree> motion_;
    Endpoint head_;
    Endpoint tail_;
    Rows controls_;
    Rows adjoint_;
    Blocks coefficients_;
    std::vector<Extraction> maps_;
    detail::Boundary<derivative_order, false> start_;
    detail::Boundary<derivative_order, true> end_;
    detail::BlockThomas<width> solver_;
};

}  // namespace motion_planner::trajectory
