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

}  // namespace mapping::fixtures
