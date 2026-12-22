#pragma once
#include "comm/comm.h"
#include <boost/lockfree/spsc_queue.hpp>
#include <utility>

namespace livox_ros {
// 仅驱动处理线程写入、主线程消费。满队列整批丢弃，序号间断可见。
class BeamQueue {
  public:
    struct Batch {
        uint64_t sequence = 0;
        std::vector<RawPacket> packets;
    };
    /** @brief 定位完成 XYZ 转换后移交同一份原始球坐标包。
     * @param[in,out] packet 所有权转入暂存区，调用方不可再解码。
     */
    void append(RawPacket &&packet) {
        // 超过一批的缓冲预算时拒绝整批，防止不完整覆盖参与评价。
        if (pending_.size() >= max_packets) {
            overflow_ = true;
            return;
        }
        pending_.push_back(std::move(packet));
    }
    /** @brief 定位回调之后尝试投递，禁止等待观测发布端。 */
    void finish() {
        if (pending_.empty()) {
            return;
        }
        ++sequence_;
        if (!overflow_ && queue_.write_available()) {
            auto batch = std::make_shared<Batch>();
            batch->sequence = sequence_;
            batch->packets.swap(pending_);
            queue_.push(batch);
        }
        pending_.clear();
        overflow_ = false;
    }
    /** @brief 主线程取出最早完成的批次。
     * @return 只读批次共享所有权，暂无数据时为空。
     */
    std::shared_ptr<const Batch> take() {
        std::shared_ptr<Batch> batch;
        queue_.pop(batch);
        return batch;
    }

  private:
    // 允许最长 2 秒的驱动发布间隔，并为包边界留一倍余量。
    static constexpr size_t max_packets = 2 * 2 * 200000 / 96 + 1;
    static constexpr size_t queue_depth = 4;
    boost::lockfree::spsc_queue<std::shared_ptr<Batch>, boost::lockfree::capacity<queue_depth>> queue_;
    std::vector<RawPacket> pending_;
    bool overflow_ = false;
    uint64_t sequence_ = 0;
};
} // namespace livox_ros
