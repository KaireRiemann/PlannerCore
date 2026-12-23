# Planner_ws · 三维规划与建图

沿用 diff_core 根目录的 ROS1 Noetic 工作空间。建图包名保持为 `boundary_mapping`，独立建图、可视化、录包回放和预测器的启动方式见[建图说明](MAPPING.md)与[预测器说明](../Perdictor_ws/README.md)。

从已有构建目录迁移时，在 Noetic 容器的 /root/ws/diff_core 下重新配置渲染器路径，避免 CMake 缓存指向旧目录。

```bash
source /opt/ros/noetic/setup.bash
catkin_make -j4 --force-cmake -DCMAKE_BUILD_TYPE=Release -DMARSIM_ROOT=/root/ws/ripneon_ws/vendor/marsim_render
source devel/setup.bash
(cd build && ctest --output-on-failure)
```

[森林仿真](FOREST_MAPPING.md)使用的本地录包位于 `src/Planner_ws/runs/forest`。该目录不纳入版本控制。渲染器为可选依赖，缺少时仍可构建建图与录包回放。
