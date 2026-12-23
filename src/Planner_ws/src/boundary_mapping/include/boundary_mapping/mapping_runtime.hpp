#pragma once

#include <boundary_mapping/map_sample.hpp>
#include <functional>
#include <memory>

namespace mapping {

/** ROS1 单写建图组件。创建、处理默认回调队列和销毁均在主线程。 */
class MappingRuntime {
public:
    using Sink = std::function<void(planning::MapSample)>;

    /** @brief 建立同戳订阅、数据库与可选的只读视图交付。
     * @param sink 值持有的接收器，写线程完成融合后调用，不得重入或等待规划。
     * 为空时按独立建图模式运行，不产生规划快照。配置或存储初始化失败抛异常。
     */
    explicit MappingRuntime(Sink sink = {});

    /** @brief 停止主队列之后释放订阅、建图实例和可选的观测线程。 */
    ~MappingRuntime();

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace mapping
