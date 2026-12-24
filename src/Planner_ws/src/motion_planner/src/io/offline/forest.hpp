#pragma once

#include "optimization/problem/problem.hpp"
#include <fstream>
#include <string>

namespace motion_planner::optimization {

/** @brief 读取固定森林请求，复用导出五次曲线的结点、时间和原始走廊。
 * @param path 按段依次存储单元、时长、面数、六个控制点及平面的文件路径。
 * @param policy 外部提供的限值与权重。
 * @return 以静止端点重建的请求，损坏或缺失时抛异常。
 */
template<int Degree>
Problem<Degree> readForest(const std::string &path, const Policy &policy) {
    std::ifstream input(path);
    Problem<Degree> problem;
    problem.policy = policy;
    std::vector<double> times_s;
    std::vector<Vector> knots;
    Vector endpoint = Vector::Zero();
    constexpr int controls_per_piece = 6;
    constexpr int max_faces = 128;
    while (input >> std::ws && input.peek() != std::char_traits<char>::eof()) {
        int cell = 0;
        int faces = 0;
        double duration_s = 0.0;
        if (!(input >> cell >> duration_s >> faces) || faces <= 0 || faces > max_faces) {
            throw std::runtime_error("invalid forest header");
        }
        times_s.push_back(duration_s);
        for (int row = 0; row < controls_per_piece; ++row) {
            if (!(input >> endpoint.x() >> endpoint.y() >> endpoint.z())) {
                throw std::runtime_error("invalid forest point");
            }
            if (row == 0) {
                knots.push_back(endpoint);
            }
        }

        // 按米制距离统一法向，几何区域不变。
        Corridor region(faces);
        for (auto &plane : region) {
            auto &normal = plane.normal;
            if (!(input >> normal.x() >> normal.y() >> normal.z() >> plane.offset_m) || !(normal.norm() > 0.0)) {
                throw std::runtime_error("invalid forest plane");
            }
            const double norm = normal.norm();
            normal /= norm;
            plane.offset_m /= norm;
        }
        problem.corridors.push_back(std::move(region));
    }
    if (times_s.empty()) {
        throw std::runtime_error("empty forest");
    }
    problem.head.col(Position) = knots.front();
    problem.tail.col(Position) = endpoint;
    problem.guide.durations_s = Eigen::Map<const Eigen::VectorXd>(times_s.data(), times_s.size());
    problem.guide.points_m.resize(times_s.size() - 1, Vector::RowsAtCompileTime);
    for (Index row = 0; row < problem.guide.points_m.rows(); ++row) {
        problem.guide.points_m.row(row) = knots[row + 1].transpose();
    }
    if (!problem.isValid()) {
        throw std::runtime_error("invalid forest request");
    }
    return problem;
}

}  // namespace motion_planner::optimization
