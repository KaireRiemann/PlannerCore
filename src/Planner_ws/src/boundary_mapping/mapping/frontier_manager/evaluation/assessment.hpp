#pragma once
#include "observation_manager/angular/coverage.hpp"
#include "local_probability_map/grid_walk.hpp"
#include "global_history_map/view_codec.hpp"

namespace mapping::beams {
// 只保留局部只读快照。占据分类和本帧风险位分开，不向地图反向写入。
struct Key {
    Index cell{};
    int direction = 0;
    /** @brief 按世界坐标、法向排序，跨环槽滑动保持身份。
     * @param other 另一个有向面。
     * @return 在稳定字典序中排在前面时为真。
     */
    bool operator<(const Key &other) const {
        if (cell != other.cell) {
            return cell < other.cell;
        }
        return direction < other.direction;
    }
    /** @brief 沿有向面法线取目标侧栅格。
     * @param steps 从自由格起的正整数步长。
     * @return 目标世界栅格编号。
     */
    Index target(int steps = 1) const;
};

class Snapshot {
  public:
    /** @brief 复制同一版本、世界系局部窗口内的历史分类和本帧风险，单写构造。
     * @param window 半开世界格范围。
     * @param width_m 粗栅格宽度（米）。
     * @param known 已裁剪到窗口的历史已知段。
     * @param risks 当前命中等风险格，不改变历史分类。
     */
    Snapshot(Box window, double width_m, const std::vector<Span> &known,
             const std::vector<Index> &risks);
    /** @brief 只读历史分类查询。
     * @param cell 世界格。
     * @return 窗内分类，窗外为空。
     */
    std::optional<State> at(Index cell) const;
    /** @brief 验证无回波方向到目标前是否出现阻挡或更早的未知边界。
     * @param origin_m 采样时雷达世界位置（米）。
     * @param unit 世界系单位方向。
     * @param distance_m 面距离（米）。
     * @param blind_m 雷达盲区（米）。
     * @return 遇到不确定或遮挡时为真。
     */
    bool obstructed(const Vec &origin_m, const Vec &unit, double distance_m, double blind_m) const;
    /** @brief 查询本帧是否在面上或紧邻格出现潜在障碍。
     * @param face 自由侧和目标侧均在快照中的有向面。
     * @return 任意一侧出现风险时为真。
     */
    bool hasRisk(const Key &face) const {
        return risks_[slot(face.cell)] || risks_[slot(face.target())];
    }
    /** @brief 获取窗口内的方向前沿。
     * @return 快照生命周期内有效的只读向量，排除窗外邻格。
     */
    const std::vector<Key> &faces() const {
        return faces_;
    }
    /** @brief 获取粗格宽度。
     * @return 单位米。
     */
    double resolution() const {
        return width_m_;
    }

  private:
    Box box_;
    double width_m_;
    std::vector<State> cells_;
    std::vector<bool> risks_;
    std::vector<Key> faces_;
    /** @brief 计算已确认在窗口内的线性偏移。
     * @param cell 世界格。
     * @return 内存槽号。
     */
    size_t slot(Index cell) const;
};

struct Policy {
    double blind_m = 0.5;
    double range_m = 8;
    double angle_deg = 15;
    double baseline_m = 0.75;
    unsigned required_views = 3;
    double min_coverage = 0.75;
    double per_view_coverage = 1.;
    double max_gain = 0.05;
    int depth_cells = 4;
    size_t capacity = 32768;
    std::optional<Box> domain;
    /** @brief 检查配置的计算预算、视差和几何范围。
     * @return 参数可用于评价时为真。
     */
    bool isValid() const;
};

enum class Status { Active, ChangeView, Dormant, Resolved, Outside };
struct Rating {
    Key face{};
    Status status = Status::Active;
    unsigned views = 0;
    double multi_coverage = 0;
    double gain = 0;
    Evidence evidence{};
    /** @brief 检查评级编码与比例。
     * @return 统计量自洽时为真。
     */
    bool isValid() const;
};

class Evaluator {
  public:
    /** @brief 构造任务级有界记忆，非法配置抛异常，单线程使用。
     * @param policy 视角、距离、面积与信息增益约束。
     */
    explicit Evaluator(Policy policy);
    /** @brief 只测量本帧证据，允许后台线程并行读取，绝不访问跨帧记忆。
     * @param before 观测前快照。
     * @param after 同一观测后的快照。
     * @param scan 已完成时间和外参校正的世界系射线。
     * @return 含消失面和新入窗面的测量，待单写线程合并历史。
     */
    std::vector<Rating> measure(const Snapshot &before, const Snapshot &after,
                                const AngularIndex &scan) const;
    /** @brief 在单个有向面上推进视点状态，不访问存储。
     * @param[in,out] rating 本批次测量，输出合并后的覆盖和状态。
     * @param[in,out] track 该面此前的有效视点，清空表示撤销记录。
     * @param center_m 世界系面中心（米）。
     * @param origin_m 观测时世界系代表雷达位置（米）。
     * @return 仅视点、掩码或休眠位变化时为真。
     */
    bool accumulate(Rating &rating, Track &track, const Vec &center_m, const Vec &origin_m) const;

  private:
    Policy policy_;
    /** @brief 合并临近视点或计入有独立视差的新样本。
     * @param[in,out] track 当前面的观测记忆。
     * @param mask 本帧非空四位覆盖码。
     * @param center_m 世界系面中心（米）。
     * @param origin_m 世界系雷达位置（米）。
     * @return 视点集合或子面位图改变时为真。
     */
    bool addView(Track &track, unsigned mask, const Vec &center_m, const Vec &origin_m) const;
};
} // namespace mapping::beams
