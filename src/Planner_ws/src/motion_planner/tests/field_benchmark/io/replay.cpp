#include "io/replay.hpp"
#include "map_manager/map_manager.hpp"
#include <fstream>
#include <memory>

namespace forest {
void replay(const std::string &file, const Visit &visit, bool every_frame, Window window) {
    // 与森林录包回放共用分辨率、量程和静态窗口证据继承规则。
    mapping::Config config;
    config.blind = 0.2;
    config.range = 12;
    if (window == Window::Global) {
        // 水平每块 4 m，窗口半宽覆盖 12 m 量程、5.5 m 位移和块中心量化误差。
        constexpr int horizontal_blocks = 11;
        constexpr int vertical_blocks = 3;
        config.blocks = {horizontal_blocks, horizontal_blocks, vertical_blocks};
    }
    config.cache_blocks = 32;
    config.ray_updates = mapping::RayUpdates::Direct;
    mapping::Mapper mapper(config, ":memory:", "forest");
    std::unique_ptr<nav::MapView> view;
    std::ifstream input(file, std::ios::binary);
    input.exceptions(std::ios::failbit | std::ios::badbit);
    constexpr int frame_count = 61;
    constexpr int stationary = 10;
    constexpr int outbound = 34;
    constexpr std::size_t max_returns = 1000000;
    for (int frame = 1; frame <= frame_count; ++frame) {
        // 仅接受固定录包的紧密小端浮点布局，不补齐缺失帧。
        std::uint64_t stamp_ns;
        std::size_t count;
        nav::Position origin;
        input >> stamp_ns >> origin.x() >> origin.y() >> origin.z() >> count;
        if (input.get() != '\n' || count > max_returns || !origin.allFinite() ||
            !stamp_ns || (view && stamp_ns <= view->stampNs())) {
            throw std::runtime_error("invalid scan");
        }
        std::vector<Eigen::Vector3f> raw(count);
        static_assert(sizeof(Eigen::Vector3f) == 3 * sizeof(float));
        input.read(reinterpret_cast<char *>(raw.data()), count * sizeof(Eigen::Vector3f));
        std::vector<mapping::Point> cloud;
        cloud.reserve(count);
        for (const auto &point : raw) {
            cloud.push_back({point.x(), point.y(), point.z()});
        }

        // 每帧刷新 MapView，不能只在评测帧构造，否则会丢失中间观测证据。
        mapper.integrate({origin.x(), origin.y(), origin.z()}, cloud, stamp_ns);
        view = std::make_unique<nav::MapView>(mapper, view.get());
        if (every_frame || frame == stationary || frame == outbound || frame == frame_count) {
            visit(frame, *view, origin);
        }
    }
    if (input.peek() != std::char_traits<char>::eof()) {
        throw std::runtime_error("unexpected trailing scan");
    }
}
}
