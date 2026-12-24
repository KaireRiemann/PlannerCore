#pragma once
#include "view_codec.hpp"

struct sqlite3;
namespace history {
using Retired = std::map<Block, std::vector<FaceId>>;
using ViewPages = std::map<Block, ViewPage>;
class History;

// 同一历史库唯一写线程持有。后台射线评估只传递版本号，不访问库或缓存。
class ViewStore {
  public:
    /** @brief 绑定已打开的历史库，建表由 History 事务负责。
     * @param db 非空借用，连接必须比本实例长寿。
     */
    explicit ViewStore(sqlite3 *db);
    /** @brief 首次启用时记录评估契约，二次打开拒绝混合不同策略。
     * @param policy 非空无损策略标识，不含运行期缓存大小。
     */
    void activate(const std::string &policy);
    /** @brief 按自由侧世界块坐标读取观测。
     * @param block 粗层块坐标。
     * @return 独立页，无记录时为空，损坏时抛异常。
     */
    ViewPage load(Block block) const;
    /** @brief 单事务更新本次变脏的完整观测页，空页对应删除。
     * @param dirty 同一版本的页，调用前已核实面身份。失败回滚整批。
     */
    void save(const ViewPages &dirty);
    /** @brief 获取当前进程内几何失效代号，用于关联异步结果。
     * @return 每批有面消失的提交递增一次。
     */
    uint64_t revision() const {
        return revision_;
    }
    /** @brief 确认采样后同一面没有消失又重建。
     * @param revision 采样时进程内代号。
     * @param block 自由侧块坐标。
     * @param id 块内面号。
     * @return 记录过期或期间发生过指定失效时为假。
     */
    bool unchanged(uint64_t revision, Block block, FaceId id) const;
    /** @brief 对重叠窗口的已缓存块仅删除失效面，无需再次访问磁盘。
     * @param revision 缓存的几何失效代号。
     * @param block 自由侧世界块。
     * @param[in,out] page 当前块副本，只在建图单写线程访问。
     * @return 失效日志完整时为真，过旧时保留输入并返回假，调用者应丢弃整页。
     */
    bool refresh(uint64_t revision, Block block, ViewPage &page) const;
    /** @brief 查询运行期间是否需要捕获几何面失效。
     * @return 评估已注册或已有磁盘记录时为真。
     */
    bool tracking() const {
        return tracking_;
    }

  private:
    friend class History;
    sqlite3 *db_;
    bool tracking_ = false;
    uint64_t revision_ = 0;
    // 与 ROS 中保留的姿态批次相同，过旧结果保守丢弃。
    static constexpr size_t revision_count = 6;
    std::array<Retired, revision_count> recent_;
    /** @brief 在几何事务提交前同步删除旧证据。
     * @param removed 已消失的面号，按自由侧块分组。
     */
    void retire(const Retired &removed);
    /** @brief 仅在几何事务成功后移动失效日志，不再分配内存。
     * @param[in,out] removed 提交完成的失效集，移动后不再使用。
     */
    void committed(Retired &&removed) noexcept;
};
} // namespace history
