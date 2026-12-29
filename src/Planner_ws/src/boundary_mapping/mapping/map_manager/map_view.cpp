#include <boundary_mapping/map_view.hpp>
#include "map_manager/map_manager.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace mapping::planning {
namespace {

/** @brief 将已有建图坐标转换为公开的世界格表示。
 * @param index 父格或子格的三轴世界编号。
 * @return 不依赖原数组的格号副本。
 */
GridIndex worldIndex(const Index &index) {
    return Eigen::Map<const GridIndex>(index.data());
}

/** @brief 从新到旧只取本次连续在窗内的决定性证据，避免换入先验冒充实测。
 * @param history 单层观测历史，调用期间由写线程独占。
 * @param index 对应层的世界格号。
 * @param stamp_ns 最新融合时刻（ROS ns）。
 * @param[in,out] oldest_ns 累计父格与全部必要子格的最早有效清除时刻，缺证时置空。
 * @return 最近决定性事件为命中时返回真。同帧清除不得覆盖命中。
 */
bool collectHit(const ObservationManager &history, const Index &index, std::uint64_t stamp_ns,
                std::optional<std::uint64_t> &oldest_ns) {
    for (std::size_t age = 0; age < history.size(); ++age) {
        const auto &frame = *history.frame(age);
        if (!inside(frame.window(), index) || !frame.stampNs() || frame.stampNs() > stamp_ns) {
            break;
        }
        const auto evidence = frame.direct(index);
        if (evidence.hit) {
            return true;
        }
        if (evidence.clearVote()) {
            if (oldest_ns) {
                oldest_ns = std::min(*oldest_ns, frame.stampNs());
            }
            return false;
        }
    }
    oldest_ns.reset();
    return false;
}

/** @brief 聚合细窗内所有子格的观测时间，任一命中均优先。
 * @param fine 与粗图同一帧的细层。
 * @param parent 世界粗格号，整个父格必须在细窗内。
 * @param stamp_ns 最新扫描时刻（ROS ns）。
 * @param[in,out] oldest_ns 累计的实测清除时间，缺证时置空。
 * @return 任一子格仍有命中风险时为真。
 */
bool childHit(const FineMap &fine, const GridIndex &parent, std::uint64_t stamp_ns,
              std::optional<std::uint64_t> &oldest_ns) {
    constexpr int refinement = 2;
    const GridIndex first = refinement * parent;
    const auto &history = fine.grid().observations();
    for (int dx = 0; dx < refinement; ++dx) {
        for (int dy = 0; dy < refinement; ++dy) {
            for (int dz = 0; dz < refinement; ++dz) {
                const Index child{first.x() + dx, first.y() + dy, first.z() + dz};
                if (collectHit(history, child, stamp_ns, oldest_ns)) {
                    return true;
                }
            }
        }
    }
    return false;
}

} // namespace

MapView::MapView(const Mapper &source, const MapView *previous_static, StaticHold hold,
                 bool retain_static_hits) {
    // 仅捕获已完成同帧融合的视图，拒绝无时钟和失败的地图。
    const auto *frame = source.observations().frame();
    if (!frame || !frame->stampNs() || !source.contains(frame->window().lo)) {
        throw std::invalid_argument("map view requires stamped observations");
    }
    stamp_ns_ = frame->stampNs();
    revision_ = frame->id();
    resolution_m_ = frame->resolution();
    lower_ = worldIndex(frame->window().lo);
    upper_ = worldIndex(frame->window().hi);

    // 在写线程复制证据，不把可变的环槽或观测历史交给规划线程。
    const GridIndex size = upper_ - lower_;
    const bool retain = previous_static && !source.fineMap() && revision_ == previous_static->revision_ + 1 &&
                        stamp_ns_ > previous_static->stamp_ns_ && resolution_m_ == previous_static->resolution_m_;
    const auto count = static_cast<std::size_t>(size.x()) * size.y() * size.z();
    if (retain) {
        parent_ = previous_static->identity_;
        tile_count_ = (size.array() + tile_width - 1) / tile_width;
        changes_.resize(tile_count_.prod());
    }
    cells_.reserve(count);
    for (int z = lower_.z(); z < upper_.z(); ++z) {
        for (int y = lower_.y(); y < upper_.y(); ++y) {
            for (int x = lower_.x(); x < upper_.x(); ++x) {
                const GridIndex grid{x, y, z};
                // 未观测格的概率不变。历史命中可能刚离开证据环，需要重新分类。
                if (retain && previous_static->contains(grid)) {
                    const auto &prior = previous_static->cells_[previous_static->offset(grid)];
                    if (retain_static_hits || prior.state != Cell::RecentHit) {
                        cells_.push_back(prior);
                        continue;
                    }
                }
                cells_.push_back(capture(source, grid));
                if (retain && cells_.back().state == Cell::Free) {
                    changes_[tileOffset((grid - lower_) / tile_width)] |= opened;
                }
            }
        }
    }

    // 只重算本帧触及的格。斜擦可能改变概率，却不能续期原来的穿越证据。
    if (retain) {
        frame->forEachObserved([&](const Index &index, const mapping::Evidence &) {
            const auto grid = worldIndex(index);
            auto &cell = cells_[offset(grid)];
            // 静态点云上的细枝只占体素的一部分。相邻射线穿过同格并不能推翻实测表面。
            // 此规则只继承连续版本的世界格，不修改底层概率、原始证据或换入先验。
            if (retain_static_hits && cell.state == Cell::RecentHit) {
                return;
            }
            const auto updated = capture(source, grid);
            if (updated.state != Cell::Unverified || cell.state != Cell::Free) {
                // 仅比较最终对规划可见的分类。续期不会使固定绝对段末的正证明失效。
                const auto tile = tileOffset((grid - lower_) / tile_width);
                if (cell.state == Cell::Free &&
                    (updated.state != Cell::Free || updated.clear_ns < cell.clear_ns)) {
                    changes_[tile] |= restricted;
                }
                if (updated.state == Cell::Free && cell.state != Cell::Free) {
                    changes_[tile] |= opened;
                }
                cell = updated;
            }
        });
    }

    // 仅静态仿真使用。命中和丢失自由分类的格子不会进入近场保留表。
    if (hold == StaticHold::SensorNeighborhood && !source.fineMap()) {
        const auto origin = frame->origin();
        holdNearField(Eigen::Map<const Position>(origin.data()), source.config().blind,
                      retain ? previous_static : nullptr);
    }

    // 近场暂停老化结束可能让同一格瞬间过期，即便本帧没有射线触及它。
    if (retain) {
        const GridIndex shape = previous_static->upper_ - previous_static->lower_;
        for (const auto &[slot, entry_ns] : previous_static->near_since_ns_) {
            const auto row = slot / shape.x();
            const GridIndex local(slot % shape.x(), row % shape.y(), row / shape.y());
            const GridIndex grid = previous_static->lower_ + local;
            if (!contains(grid)) {
                continue;
            }
            const auto current = near_since_ns_.find(offset(grid));
            if (current == near_since_ns_.end() || current->second != entry_ns) {
                changes_[tileOffset((grid - lower_) / tile_width)] |= restricted;
            }
        }
    }
}

std::size_t MapView::tileOffset(const GridIndex &tile) const {
    return tile.x() + static_cast<std::size_t>(tile_count_.x()) * (tile.y() + tile_count_.y() * tile.z());
}

bool MapView::touched(const MapView &prior, const Box &area, std::uint8_t mask) const {
    if (!parent_ || prior.identity_ != parent_ || !area.isValid()) {
        return true;
    }
    const auto first = locate(area.lower_m.array() - resolution_m_);
    const auto last = locate(area.upper_m.array() + resolution_m_);
    if (!first || !last || !prior.contains(*first) || !prior.contains(*last)) {
        return true;
    }

    // 所有世界格均在两版窗口内，按新窗口分块检查变化掩码。
    const GridIndex low = (*first - lower_) / tile_width;
    const GridIndex high = (*last - lower_) / tile_width;
    for (int z = low.z(); z <= high.z(); ++z) {
        for (int y = low.y(); y <= high.y(); ++y) {
            for (int x = low.x(); x <= high.x(); ++x) {
                if (changes_[tileOffset({x, y, z})] & mask) {
                    return true;
                }
            }
        }
    }
    return false;
}

bool MapView::preserves(const MapView &prior, const Box &region, const Query &query) const {
    if (!query.isValid() || query.until_ns < stamp_ns_ || !region.isValid()) {
        return false;
    }
    const Position radius = Position::Constant(query.half_extent_m);
    return !touched(prior, {region.lower_m - radius, region.upper_m + radius}, restricted);
}

bool MapView::mayOpen(const MapView &prior, const Box &area) const {
    return touched(prior, area, opened);
}

void MapView::holdNearField(const Position &origin_m, double blind_m, const MapView *previous) {
    const Position radius = Position::Constant(blind_m + resolution_m_);
    const auto first = locate(origin_m - radius);
    const auto last = locate(origin_m + radius);
    if (!first || !last) {
        return;
    }

    // 滚动窗口中同一世界格的线性地址可能改变，必须分别在两版快照中定位。
    const auto remember = [&](const GridIndex &grid) {
        const auto slot = offset(grid);
        if (cells_[slot].state != Cell::Free) {
            return;
        }
        std::uint64_t entry_ns = stamp_ns_;
        if (previous && previous->contains(grid)) {
            const auto prior = previous->near_since_ns_.find(previous->offset(grid));
            if (prior != previous->near_since_ns_.end()) {
                entry_ns = prior->second;
            }
        }
        near_since_ns_.emplace(slot, entry_ns);
    };
    for (int z = first->z(); z <= last->z(); ++z) {
        for (int y = first->y(); y <= last->y(); ++y) {
            for (int x = first->x(); x <= last->x(); ++x) {
                remember({x, y, z});
            }
        }
    }
}

MapView::Evidence MapView::capture(const Mapper &source, const GridIndex &grid) const {
    const Index index{grid.x(), grid.y(), grid.z()};
    const auto layers = source.layers(index);
    Evidence cell;
    cell.clear_ns = stamp_ns_;

    // 近期命中覆盖尚未翻转的空闲概率，细层缺证不能用父格代替。
    const bool hit = collectHit(source.observations(), index, stamp_ns_, cell.clear_ns);
    const bool fine_hit = layers.refined &&
        childHit(*source.fineMap(), grid, stamp_ns_, cell.clear_ns);
    if (hit || fine_hit) {
        cell.state = Cell::RecentHit;
    } else if (layers.strict() == State::Occupied) {
        cell.state = Cell::Occupied;
    } else if (layers.strict() == State::Free) {
        cell.state = cell.clear_ns ? Cell::Free : Cell::Unverified;
    }
    return cell;
}

bool Box::isValid() const {
    return lower_m.allFinite() && upper_m.allFinite() &&
           (lower_m.array() <= upper_m.array()).all();
}

bool Query::isValid() const {
    return until_ns > 0 && evidence_age_ns > 0 &&
           std::isfinite(half_extent_m) && half_extent_m >= 0;
}

Box MapView::bounds() const {
    return {lower_.cast<double>() * resolution_m_, upper_.cast<double>() * resolution_m_};
}

bool MapView::contains(const GridIndex &index) const {
    return (index.array() >= lower_.array()).all() && (index.array() < upper_.array()).all();
}

std::size_t MapView::offset(const GridIndex &index) const {
    const GridIndex local = index - lower_;
    const GridIndex size = upper_ - lower_;
    return local.x() + static_cast<std::size_t>(size.x()) * (local.y() + size.y() * local.z());
}

std::optional<GridIndex> MapView::locate(const Position &position_m) const {
    // 转整数前在浮点域排除非有限值和越界坐标。
    const Position grid = (position_m / resolution_m_).array().floor();
    if (!grid.allFinite() || (grid.array() < lower_.cast<double>().array()).any() ||
        (grid.array() >= upper_.cast<double>().array()).any()) {
        return std::nullopt;
    }
    return grid.cast<int>();
}

std::optional<Position> MapView::center(const GridIndex &index) const {
    if (!contains(index)) {
        return std::nullopt;
    }
    return (index.cast<double>().array() + 0.5) * resolution_m_;
}

Cell MapView::inspect(const GridIndex &index, const Query &query) const {
    if (!contains(index)) {
        return Cell::Outside;
    }
    if (!query.isValid() || query.until_ns < stamp_ns_) {
        return Cell::Unverified;
    }

    // 正向证据可随时间失效，即使没有下一帧地图更新也不例外。
    const auto slot = offset(index);
    const auto &cell = cells_[slot];
    if (cell.state != Cell::Free || query.until_ns - *cell.clear_ns <= query.evidence_age_ns) {
        return cell.state;
    }

    // 只扣除已在近场内连续停留的时间。入场前的年龄和未来使用时长仍全额计入，
    // 因此过期后才进入近场不能恢复通行，离开近场也不会延长远处证据的寿命。
    const auto held = near_since_ns_.find(slot);
    if (held == near_since_ns_.end()) {
        return Cell::Expired;
    }
    const auto freeze_ns = std::max(*cell.clear_ns, held->second);
    const auto age_ns = (freeze_ns - *cell.clear_ns) + (query.until_ns - stamp_ns_);
    return age_ns <= query.evidence_age_ns ? Cell::Free : Cell::Expired;
}

} // namespace mapping::planning
