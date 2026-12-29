#include "io/replay.hpp"
#include "planning/selection.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>

namespace {
using namespace motion_planner::navigation;
constexpr int episode_frames = 10;
constexpr int warmup_frames = 1;
constexpr int maximum_items = 4096;

/** @brief 按行输出父轨几何、真实时间和精确控制点，后续两版读取相同输入。
 * @param[out] stream 测试进程拥有的文本流，双精度往返编码。
 * @param parent 可空父轨，缺失时保留静止请求。
 */
void save(std::ostream &stream, const Plan &parent) {
    stream << static_cast<bool>(parent) << '\n';
    if (!parent) {
        return;
    }
    stream << parent->start_s << ' ' << parent->route.final << ' ' << parent->ends_s.size() << '\n';
    for (const auto &point : parent->route.guide_m) {
        stream << point.transpose() << '\n';
    }
    for (std::size_t index = 0; index < parent->ends_s.size(); ++index) {
        const auto &region = parent->route.regions[index];
        stream << parent->ends_s[index] << '\n' << parent->coefficients[index] << '\n';
        for (const auto &control : parent->polygons[index]) {
            stream << control.transpose() << '\n';
        }
        stream << region.bounds.lower_m.transpose() << '\n' << region.bounds.upper_m.transpose() << '\n';
        stream << region.cuts.size() << '\n';
        for (const auto &cut : region.cuts) {
            stream << cut.normal.transpose() << ' ' << cut.limit_m << '\n';
        }
    }
}

/** @brief 读取冻结父轨，重建米秒制世界系轨迹。文件损坏立即中止。
 * @param[in,out] stream 按时间排列的可信夹具。
 * @return 空表示基准在该段起点未生成父轨，否则返回共享只读轨迹。
 */
Plan read(std::istream &stream) {
    bool present;
    stream >> present;
    if (!present) {
        return {};
    }
    auto parent = std::make_shared<Flight>();
    parent->generation = 1;
    parent->channel_id = 1;
    int count;
    stream >> parent->start_s >> parent->route.final >> count;
    if (count <= 0 || count > maximum_items) {
        throw std::runtime_error("invalid segment count");
    }
    const auto vector = [&stream](Position &point) {
        stream >> point.x() >> point.y() >> point.z();
    };
    parent->route.guide_m.resize(count + 1);
    for (auto &point : parent->route.guide_m) {
        vector(point);
    }
    parent->route.raw_m = parent->route.guide_m;

    // 幂基和 Bernstein 多边形同时保留，避免通过再次拟合改变初始状态。
    for (int index = 0; index < count; ++index) {
        stream >> parent->ends_s.emplace_back();
        auto &coefficients = parent->coefficients.emplace_back();
        for (int row = 0; row < coefficients.rows(); ++row) {
            for (int axis = 0; axis < coefficients.cols(); ++axis) {
                stream >> coefficients(row, axis);
            }
        }
        for (auto &point : parent->polygons.emplace_back()) {
            vector(point);
        }
        auto &region = parent->route.regions.emplace_back();
        vector(region.bounds.lower_m);
        vector(region.bounds.upper_m);
        int cuts;
        stream >> cuts;
        if (cuts < 0 || cuts > maximum_items) {
            throw std::runtime_error("invalid facet count");
        }
        region.cuts.resize(cuts);
        for (auto &cut : region.cuts) {
            vector(cut.normal);
            stream >> cut.limit_m;
        }
    }
    if (!parent->isValid()) {
        throw std::runtime_error("invalid frozen parent");
    }
    return parent;
}

/** @brief 独立检查交付轨迹的真实起点和全段地图，记录统一时间、能量及剩余距离。
 * @param frame 录包序号。
 * @param job 已冻结的同戳请求。
 * @param result 本帧独立求解结果，保留旧轨时仅计执行质量。
 * @param settings 与在线一致的物理配置。
 */
void report(int frame, const Request &job, const Result &result, const Settings &settings) {
    const auto &stats = result.stages;
    const bool kept = result.outcome == Outcome::KeptActive;
    const auto chosen = kept ? job.previous : result.flight;
    std::cout << frame << ',' << bool(job.previous) << ',' << bool(result.flight) << ',' << kept
              << ',' << stats.feasible << ',' << stats.solves << ',' << stats.iterations
              << ',' << stats.search_ms << ',' << stats.corridor_ms << ',' << stats.solve_ms
              << ',' << result.elapsed_ms << ',' << stats.exit_speed_m_s << ',' << stats.backup_ms;
    if (!chosen) {
        std::cout << ",,,,\n";
        return;
    }
    constexpr double tolerance = 1e-7;
    const State error = chosen->evaluate(job.switch_s) - job.head;
    if (!result.isValid() || !error.allFinite() || error.cwiseAbs().maxCoeff() > tolerance ||
        chosen->review(*job.sample->view, settings, job.switch_s) != Verdict::Clear) {
        throw std::runtime_error("invalid delivery");
    }
    const auto value = quality(*chosen, job, settings);
    const double duration_s = chosen->start_s + chosen->ends_s.back() - job.switch_s;
    const double remaining_m = (job.goal_m - chosen->route.guide_m.back()).norm();
    std::cout << ',' << duration_s << ',' << value.length_m << ',' << remaining_m
              << ',' << value.snap_energy << '\n';
}
}  // namespace

/** @brief 每十帧冻结一个独立基准父轨，帧内结果禁止反馈给下一帧的物理状态。
 * @param argc 进程参数数目。
 * @param argv 点云、父轨文本路径和可选的基准生成标志，进程存续期间借用。
 * @return 回放成功返回零，输入或连续性不合法时失败。
 */
int main(int argc, char **argv) {
    const bool record = argc == 4 && std::string(argv[3]) == "--record";
    if (!record && argc != 3) {
        return EXIT_FAILURE;
    }
    std::fstream file(argv[2], record ? std::ios::out : std::ios::in);
    file.exceptions(std::ios::badbit | std::ios::failbit);
    file << std::setprecision(std::numeric_limits<double>::max_digits10);
    const Settings settings;
    Plan parent;
    ChannelMemory memory;
    std::shared_ptr<const MapView> proof;
    int inherited = 0;
    Position goal_m;
    std::cout << "frame,moving,ready,kept,feasible,solves,steps,search_ms,ciri_ms,solve_ms,worker_ms,exit_speed_m_s,backup_ms,"
                 "duration_s,length_m,remaining_m,snap\n";
    forest::replay(argv[1], [&](int frame, const MapView &map, const Position &origin) {
        if (frame <= warmup_frames) {
            return;
        }
        auto sample = std::make_shared<mapping::planning::MapSample>();
        sample->position_m = origin;
        sample->map_id = "forest";
        sample->frame_id = "world";
        sample->view = std::make_shared<MapView>(map);
        Request job;
        job.sample = sample;
        job.generation = 1;
        job.switch_s = map.stampNs() / ns_per_s + settings.lead_s;
        job.head.col(Location) = origin;
        const int offset = frame - warmup_frames - 1;
        const bool first = offset % episode_frames == 0;
        if (first) {
            memory = {};
            proof.reset();
            constexpr double target_distance_m = 36;
            const double angle_rad = (offset / episode_frames) * std::acos(-1.0) / 3;
            goal_m = origin + target_distance_m * Position(std::cos(angle_rad), std::sin(angle_rad), 0);
        } else if (parent && job.switch_s < parent->start_s + parent->ends_s.back()) {
            job.parent = 1;
            job.previous = parent;
            job.head = parent->evaluate(job.switch_s);
        }

        // 逐帧比较增量与完整预测，只有上一帧完整放行的同一父轨可继承。
        if (job.previous) {
            int reused = 0;
            const auto prior = proof.get();
            const auto incremental = parent->updateForecast(map, settings, job.switch_s, prior, reused);
            const auto complete = parent->forecast(map, settings, job.switch_s);
            if (incremental.verdict != complete.verdict || incremental.clear_until_s != complete.clear_until_s ||
                incremental.interval_end_s != complete.interval_end_s) {
                throw std::runtime_error("forecast mismatch");
            }
            inherited += reused;
            proof = complete.verdict == Verdict::Clear ? sample->view : nullptr;
        }

        // 每个输入独立获得同样的单调墙钟预算，地图融合与文件读取不计入。
        job.goal_m = goal_m;
        job.memory = memory;
        const std::chrono::duration<double> budget(settings.lead_s - handoff_guard_s);
        job.deadline = Clock::now() + std::chrono::duration_cast<Clock::duration>(budget);
        const auto result = plan(job, settings);
        report(frame, job, result, settings);
        memory = result.memory;
        if (first && record) {
            parent = result.flight;
            save(file, parent);
        } else if (first) {
            parent = read(file);
        }
    }, true, forest::Window::Global);
    std::cerr << "inherited_segments=" << inherited << '\n';
}
