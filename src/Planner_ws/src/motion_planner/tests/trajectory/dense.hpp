#pragma once

#include "fixture.hpp"

namespace checks {

/** @brief 直接在分段幂基上组装全约束系统，用长双精度求解，不复用 B 样条算法。
 * @param data 三维夹持样本，时长单位秒。
 * @return 每段归一化升幂系数，按段串联。
 */
inline Eigen::MatrixXd denseReference(const Fixture &data) {
    using Dense = Eigen::Matrix<long double, Eigen::Dynamic, Eigen::Dynamic>;
    constexpr int order = degree + 1;
    const int pieces = data.times_s.size();
    const int unknowns = pieces * order;
    Dense system = Dense::Zero(unknowns, unknowns);
    Dense rhs = Dense::Zero(unknowns, dimension);
    int row = 0;

    // 左端仅一个幂次有贡献，右端累加全部高阶项，物理导数均含 h^(-r)。
    const auto add = [&](int piece, int rank, bool right, int sign) {
        const int last = right ? degree : rank;
        for (int power = rank; power <= last; ++power) {
            long double weight = sign;
            for (int index = 0; index < rank; ++index) {
                weight *= (power - index) / static_cast<long double>(data.times_s(piece));
            }
            system(row, piece * order + power) = weight;
        }
    };

    // 端点约束和相邻段在每个内点的两侧插值及一至 p−1 阶连续约束。
    for (int rank = 0; rank < derivative; ++rank) {
        add(0, rank, false, 1);
        rhs.row(row++) = data.head.col(rank).transpose().cast<long double>();
        add(pieces - 1, rank, true, 1);
        rhs.row(row++) = data.tail.col(rank).transpose().cast<long double>();
    }
    for (int piece = 1; piece < pieces; ++piece) {
        add(piece - 1, 0, true, 1);
        rhs.row(row++) = data.points.row(piece - 1).cast<long double>();
        add(piece, 0, false, 1);
        rhs.row(row++) = data.points.row(piece - 1).cast<long double>();
        for (int rank = 1; rank < degree; ++rank) {
            add(piece - 1, rank, true, 1);
            add(piece, rank, false, -1);
            ++row;
        }
    }
    return system.partialPivLu().solve(rhs).cast<double>();
}

}  // namespace checks
