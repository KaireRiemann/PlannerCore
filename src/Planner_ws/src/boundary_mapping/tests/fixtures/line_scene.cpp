#include "line_scene.hpp"
#include "map_manager/map_manager.hpp"

namespace mapping::fixtures {

planning::MapSample lineScene(std::uint64_t stamp_ns, bool hit) {
    Config config;
    config.resolution = 1.0;
    config.blind = 0.0;
    config.blocks = {3, 3, 3};
    planning::MapSample sample;
    sample.map_id = "offline";
    sample.frame_id = "world";
    sample.position_m = {1.5, 0.5, 0.5};

    // 仅 x 轴一行可见，命中场景仍保留同帧穿越射线。
    Mapper mapper(config, ":memory:", sample.map_id);
    const Point background{6.5, 0.5, 0.5};
    const Point obstacle{3.5, 0.5, 0.5};
    mapper.integrate({0.5, 0.5, 0.5}, {background, hit ? obstacle : background}, stamp_ns);
    sample.view = std::make_shared<const planning::MapView>(mapper);
    return sample;
}

planning::MapView detourScene(std::uint64_t first_ns, bool both_sides) {
    Config config;
    config.resolution = 1.0;
    config.blind = 0.0;
    config.blocks = {3, 3, 3};
    Mapper mapper(config, ":memory:", "detour");

    // 以连续平行射线覆盖格点两侧，中心层留出横向绕行空间。
    std::shared_ptr<const planning::MapView> view;
    auto stamp_ns = first_ns;
    for (const double height_m : {-0.5, 0.5}) {
        const double upper_m = both_sides ? 2.5 : 1.5;
        for (double lateral_m = -1.5; lateral_m <= upper_m; lateral_m += config.resolution) {
            const Point background{8.5, lateral_m, height_m};
            mapper.integrate({0.5, lateral_m, height_m}, {background, background}, stamp_ns);
            view = std::make_shared<const planning::MapView>(mapper, view.get());
            ++stamp_ns;
        }
    }

    // 最后一次命中优先于此前的清空观测。
    mapper.integrate({0.5, 0.5, 0.5}, {{3.5, 0.5, 0.5}}, stamp_ns);
    return planning::MapView(mapper, view.get());
}

}  // namespace mapping::fixtures
