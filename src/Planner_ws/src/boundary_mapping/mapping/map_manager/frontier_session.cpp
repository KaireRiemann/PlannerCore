#include "frontier_session.hpp"
#include <algorithm>
#include <locale>
#include <sstream>

namespace mapping::beams {
namespace {
/** @brief 生成不依赖系统地区和十进制舍入的证据策略标识。
 * @param policy 已校验的覆盖、几何和收益配置。
 * @param width_m 地图格宽（米）。
 * @return 用于拒绝不兼容记录的稳定字符串。
 */
std::string signature(const Policy &policy, double width_m) {
    std::ostringstream output;
    output.imbue(std::locale::classic());
    output << "views-v1/" << std::hexfloat << width_m << '/' << policy.range_m << '/' << policy.blind_m
           << '/' << policy.angle_deg << '/' << policy.baseline_m << '/' << policy.required_views << '/'
           << policy.per_view_coverage << '/' << policy.min_coverage << '/' << policy.max_gain << '/'
           << policy.depth_cells;
    if (policy.domain) {
        for (const auto &edge : {policy.domain->lo, policy.domain->hi}) {
            for (int coordinate : edge) {
                output << '/' << coordinate;
            }
        }
    }
    return output.str();
}
} // namespace

FrontierSession::FrontierSession(ViewStore &store, const Policy &policy, double width_m)
    : store_(store), evaluator_(policy), width_m_(width_m), capacity_(policy.capacity) {
    if (!std::isfinite(width_m) || width_m <= 0) {
        throw std::invalid_argument("invalid frontier resolution");
    }
    store_.activate(signature(policy, width_m));
}

uint64_t FrontierSession::move(Box window) {
    checkBox(window);
    const auto revision = store_.revision();
    if (window_ && window_->lo == window.lo && window_->hi == window.hi && current_ == revision) {
        return current_;
    }
    if (origin(blockOf(window.lo)) != window.lo || origin(blockOf(window.hi)) != window.hi) {
        throw std::invalid_argument("unaligned frontier window");
    }

    // 历史变更已落盘，重叠区仅剔除失效的有向面。滑出不生成删除或未知票。
    for (auto iter = cache_.begin(); iter != cache_.end();) {
        const size_t original = iter->second.size();
        if (inside(window, origin(iter->first)) &&
            store_.refresh(current_, iter->first, iter->second)) {
            stats_.resident_faces -= original - iter->second.size();
            ++iter;
            continue;
        }
        stats_.resident_faces -= iter->second.size();
        iter = cache_.erase(iter);
    }
    window_ = window;
    current_ = revision;
    return current_;
}

ViewPage FrontierSession::take(Block block) {
    auto entry = cache_.extract(block);
    if (entry.empty()) {
        ++stats_.reads;
        return store_.load(block);
    }
    stats_.resident_faces -= entry.mapped().size();
    return std::move(entry.mapped());
}

void FrontierSession::retain(Block block, ViewPage &&page) {
    if (!inside(*window_, origin(block)) || page.size() > capacity_ - stats_.resident_faces) {
        return;
    }
    const size_t count = page.size();
    cache_.emplace(block, std::move(page));
    stats_.resident_faces += count;
}

bool FrontierSession::merge(ViewPage &page, Rating &row, const Vec &origin_m) const {
    const FaceId id = faceId(row.face.cell, row.face.direction);
    const auto center = Surface{row.face.cell, row.face.direction, width_m_}.center();
    auto found = page.find(id);
    if (found == page.end()) {
        Track fresh;
        if (!evaluator_.accumulate(row, fresh, center, origin_m)) {
            return false;
        }
        page.emplace(id, std::move(fresh));
        return true;
    }

    // 风险、有效回波或真实增益会撤销原有追踪，不能遗留空记录。
    const bool changed = evaluator_.accumulate(row, found->second, center, origin_m);
    if (found->second.views.empty()) {
        page.erase(found);
    }
    return changed;
}

void FrontierSession::apply(std::vector<Rating> &rows, const Vec &origin_m, uint64_t revision) {
    if (!window_ || current_ != store_.revision() || !origin_m.allFinite() || revision > current_) {
        throw std::logic_error("outdated frontier session");
    }

    // 已消失过的面即使同址重建也不能继承排队中的观测。已解决事件仅用于报告。
    const auto stale = [&](const Rating &row) {
        const auto &face = row.face;
        return row.status != Status::Resolved &&
               !store_.unchanged(revision, blockOf(face.cell), faceId(face.cell, face.direction));
    };
    const auto obsolete = std::remove_if(rows.begin(), rows.end(), stale);
    stats_.stale += rows.end() - obsolete;
    rows.erase(obsolete, rows.end());

    // 仅索引本帧涉及的面，保留原始发布顺序。按块搬移所有权而非复制整个窗口。
    std::map<Block, std::vector<size_t>> groups;
    for (size_t index = 0; index < rows.size(); ++index) {
        if (rows[index].status == Status::Active) {
            groups[blockOf(rows[index].face.cell)].push_back(index);
        }
    }
    ViewPages dirty;
    for (const auto &[block, indices] : groups) {
        auto page = take(block);
        bool changed = false;
        for (size_t index : indices) {
            changed |= merge(page, rows[index], origin_m);
        }
        if (changed) {
            dirty.emplace(block, std::move(page));
        } else {
            retain(block, std::move(page));
        }
    }

    // 脏页在提交前始终不在缓存。异常时由局部对象释放，下次从上个提交恢复。
    store_.save(dirty);
    stats_.writes += dirty.size();
    for (auto &[block, page] : dirty) {
        retain(block, std::move(page));
    }
}
} // namespace mapping::beams
