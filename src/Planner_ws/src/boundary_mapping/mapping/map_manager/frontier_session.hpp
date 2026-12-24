#pragma once
#include "frontier_manager/evaluation/assessment.hpp"
#include "global_history_map/view_store.hpp"

namespace mapping::beams {
struct SessionStats {
    size_t resident_faces = 0;
    size_t reads = 0;
    size_t writes = 0;
    size_t stale = 0;
    /** @brief 检查稳态缓存预算。
     * @param capacity 可驻留的最大有向面数。
     * @return 未超过限制时为真。
     */
    bool isValid(size_t capacity) const {
        return resident_faces <= capacity;
    }
};

// 建图线程唯一持有，后台仅执行与持久层无关的 Evaluator::measure。
class FrontierSession {
  public:
    /** @brief 绑定地图的观测存储，检查可跨任务复用的策略。
     * @param store 单写端借用，必须比会话长寿。
     * @param policy 本次任务的覆盖与视点设置。
     * @param width_m 粗层格宽（米）。
     */
    FrontierSession(ViewStore &store, const Policy &policy, double width_m);
    /** @brief 在几何提交后同步窗口，滑出即释放，滑入按访问加载。
     * @param window 按块对齐的世界格半开区间。
     * @return 交给后台评估的几何失效代号。
     */
    uint64_t move(Box window);
    /** @brief 依照采样顺序应用同帧证据，提交成功后才能发布。
     * @param[in,out] rows 后台测量，回填任务状态，移除已失效的过期面。
     * @param origin_m 采样时雷达的世界坐标（米）。
     * @param revision 对应 move 返回的代号。
     */
    void apply(std::vector<Rating> &rows, const Vec &origin_m, uint64_t revision);
    /** @brief 查询稳态缓存及本会话累计工作量。
     * @return 逻辑页读写计数，不含几何事务中的清理。
     */
    SessionStats stats() const {
        return stats_;
    }

  private:
    ViewStore &store_;
    Evaluator evaluator_;
    double width_m_;
    size_t capacity_;
    std::optional<Box> window_;
    uint64_t current_ = 0;
    ViewPages cache_;
    SessionStats stats_;

    /** @brief 从热缓存移出整页，未命中时仅按主键读取一个块。
     * @param block 自由侧所属块。
     * @return 当前页所有权。
     */
    ViewPage take(Block block);
    /** @brief 在窗口和面预算允许时缓存提交后的页，溢出仅影响驻留。
     * @param block 世界块号。
     * @param[in,out] page 已提交的完整页，调用后不可再用。
     */
    void retain(Block block, ViewPage &&page);
    /** @brief 对一条方向观测进行归并，空证据不创建记录。
     * @param[in,out] page 自由侧块的全部记录。
     * @param[in,out] row 待更新的覆盖和状态。
     * @param origin_m 当前帧雷达位置（世界系米）。
     * @return 本页是否变化。
     */
    bool merge(ViewPage &page, Rating &row, const Vec &origin_m) const;
};
} // namespace mapping::beams
