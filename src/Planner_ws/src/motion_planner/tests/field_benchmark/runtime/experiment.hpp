#pragma once
#include "core/solve.hpp"
#include "frontend/guide.hpp"
#include <functional>

namespace forest {
enum class Experiment { Native, Compare, Fixed };

struct Scene {
    Field native;
    Field imported;
    std::optional<Problem> bound;
    double native_ms = 0;
    double ciri_ms = 0;
    double import_ms = 0;

    /** @brief 检查计时和导入来源，允许不同前端独立失败。
     * @return 计时非负且已有导入场时一定有相应的绑定问题。
     */
    bool isValid() const {
        return native_ms >= 0 && ciri_ms >= 0 && import_ms >= 0 && (!imported || bound);
    }
};

using Control = std::function<void(const nav::MapView &, const nav::Query &, const Guide &, Scene &)>;

/** @brief 同步回放冻结地图并向标准输出写出各方向实验。
 * @param file 逐帧点云文件。
 * @param experiment 单次原生、对照或限次消融。
 * @param control 仅对照入口提供的同步几何构造器，调用期借用。
 * @return 成功返回零，参数不一致、回放或复核失败返回非零。
 */
int runExperiment(const std::string &file, Experiment experiment, const Control &control);
}
