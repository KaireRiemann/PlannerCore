#include "streaming/session.hpp"
#include "frontend/guide.hpp"

namespace forest {
namespace {
using Milliseconds = std::chrono::duration<double, std::milli>;

/** @brief 调用第一阶段同深度的场和硬覆盖双重证明。
 * @param field 冻结快照。
 * @param controls 七次闭段控制点，世界系米。
 * @return 库的原始证书，失败时保留诊断。
 */
dc::ProofResult prove(const Field &field, const nav::Path &controls) {
    dc::ProofOptions options;
    options.max_subdivision_depth = opt::SolveOptions{}.verification_depth;
    return dc::certifyBezier(*field, controls, options);
}

/** @brief 对原始控制点在当帧证据上执行连续地图检查。
 * @param map 单层当前地图。
 * @param query 米制机体查询。
 * @param controls 同一条原始闭段的米制控制点。
 * @return 全段有物理安全证据时为真。
 */
bool sweep(const nav::MapView &map, const nav::Query &query, const nav::Path &controls) {
    constexpr std::size_t budget = 64;
    mapping::planning::SepticPiece polygon;
    if (controls.size() != polygon.size()) {
        return false;
    }
    std::copy(controls.begin(), controls.end(), polygon.begin());
    return map.checkMotion(polygon, query, budget) == nav::Verdict::Clear;
}

/** @brief 计算两个世界格心集合的精确单向差集。
 * @param source 需要检查的风险格心（米）。
 * @param known 已有参考集合，同一网格。
 * @return 仅在源集合出现的格心。
 */
RiskSet difference(const RiskSet &source, const RiskSet &known) {
    RiskSet result;
    std::set_difference(source.begin(), source.end(), known.begin(), known.end(),
                        std::inserter(result, result.end()));
    return result;
}
}

Field FieldSession::restart(const dc::ObstacleMap &obstacles) {
    auto created = dc::CorridorSession::create(obstacles, {domain_.lower_m, domain_.upper_m}, nativeOptions());
    if (!created) {
        return {};
    }
    for (const auto &path : paths_m_) {
        if (!created->addSeed(path)) {
            return {};
        }
    }
    auto field = created->publish();
    if (!field || !dc::audit(**field, obstacles, dc::AuditMode::DualMultiFace)) {
        return {};
    }
    session_.emplace(std::move(*created));
    return *field;
}

Field FieldSession::initialize(const nav::MapView &map, const nav::Query &query, const Seeds &paths_m) {
    if (!paths_m_.empty() || paths_m.empty() || query.until_ns != map.stampNs()) {
        return {};
    }
    nav::Path vertices;
    for (const auto &path : paths_m) {
        if (path.size() < 2 || path.front() != paths_m.front().front() || path.back() != paths_m.front().back()) {
            return {};
        }
        vertices.insert(vertices.end(), path.begin(), path.end());
    }

    // 整个联合域一次采集，包含不同通道间的全部未知体素。
    resolution_m_ = map.resolutionM();
    body_m_ = query.half_extent_m;
    paths_m_ = paths_m;
    domain_ = nativeDomain(map, query, vertices);
    previous_ = captureRisks(map, query, domain_);
    return restart(obstaclesFor(map, query, previous_));
}

bool Stream::initialize(const nav::MapView &map, const nav::Query &query, const nav::Path &guide_m) {
    if (original_ || !pieces_.empty()) {
        return false;
    }
    original_ = fields_.initialize(map, query, {guide_m});
    if (!original_) {
        return false;
    }

    // 用原生耦合组建立静止两端的可交付曲线，时长与控制点在后续帧完全固定。
    const auto hard = freeProblem(guide_m, workspace(map, query));
    const opt::SolveOptions options;
    const opt::Coordinates coordinates(hard, options.minimum_s, options.scales);
    const auto trial = solve(hard, coordinates, Mode::Field, original_, {ProofMode::Reuse, true, Metric::Coupled});
    if (!trial.isValid()) {
        return false;
    }
    const auto &state = trial.solution.best->physical;
    Problem::Curve curve;
    curve.generate(state.points_m, hard.head, hard.tail, state.durations_s);

    // 保存原库未修改的逐段证明及源快照，避免变更身份后误用连续编号。
    const opt::Operators extraction(degree, opt::Position, 0);
    for (const auto &block : curve.normalizedCoefficients()) {
        auto &piece = pieces_.emplace_back();
        const opt::Points controls = extraction.tree.front() * block;
        for (const auto &row : controls.rowwise()) {
            piece.controls.emplace_back(row.transpose());
        }
        piece.source = prove(original_, piece.controls);
        if (!piece.source || !piece.source.field_certified || !piece.source.polytope_certified ||
            !sweep(map, query, piece.controls)) {
            return false;
        }
    }
    return !pieces_.empty();
}

Field FieldSession::advance(const nav::MapView &map, const nav::Query &query, const RiskSet &risks,
                      FrameStats &stats) {
    if (!session_) {
        stats.restarted = true;
        return restart(obstaclesFor(map, query, risks));
    }
    const auto removed = difference(previous_, risks);
    const auto added = difference(risks, previous_);
    stats.removed = removed.size();
    stats.added = added.size();

    // 删除精确匹配的旧实体后再提交新增风险。中间状态绝不发布，失败由调用方清除会话。
    if (!removed.empty() && !session_->removeObstacles(obstaclesFor(map, query, removed))) {
        return {};
    }
    if (!added.empty()) {
        const auto report = session_->addObstacles(obstaclesFor(map, query, added));
        if (!report) {
            return {};
        }
        stats.invalidated = report->invalidated.size();
        stats.clipped = report->clipped_cells;
        stats.blocked = report->blocked.size();
        if (stats.blocked) {
            return {};
        }
    }

    // 复审与会话同代的实体索引。另有表外完整重建交叉复审。
    const auto field = session_->publish();
    if (!field || session_->map().size() != risks.size() ||
        !dc::audit(**field, session_->map(), dc::AuditMode::DualMultiFace)) {
        return {};
    }
    return *field;
}

bool Stream::migrate(const Field &field, FrameStats &stats) const {
    bool clear = true;
    for (const auto &piece : pieces_) {
        stats.leaves += piece.source.certified_leaf_count;
        const auto migration = dc::revalidateProof(*original_, *field, piece.source);
        if (migration) {
            stats.retained += migration->retained;
            if (migration->complete()) {
                ++stats.reused;
                continue;
            }
        }

        // 新族、删除单元或多单元界证据不齐时重证整段，不推断丢失叶的几何状态。
        const auto fresh = prove(field, piece.controls);
        clear = clear && fresh && fresh.field_certified && fresh.polytope_certified;
    }
    return clear;
}

void Stream::compareProofs(const Field &field, bool direct_first, FrameStats &stats) const {
    // 两侧都遍历所有段，避免失败短路改变工作量。
    const auto direct = [&]() {
        const auto start = nav::Clock::now();
        bool clear = true;
        for (const auto &piece : pieces_) {
            const auto fresh = prove(field, piece.controls);
            clear = clear && fresh && fresh.field_certified && fresh.polytope_certified;
        }
        stats.reference_clear = clear;
        stats.proof_ms = Milliseconds(nav::Clock::now() - start).count();
    };
    const auto reuse = [&]() {
        const auto start = nav::Clock::now();
        stats.migrated_clear = migrate(field, stats);
        stats.reuse_ms = Milliseconds(nav::Clock::now() - start).count();
    };
    if (direct_first) {
        direct();
        reuse();
    } else {
        reuse();
        direct();
    }
}

Snapshots FieldSession::refresh(const nav::MapView &map, const nav::Query &query, bool cold_first) {
    // 1. 固定域越窗时丢弃会话，禁止用旧图填充新的未知格。
    Snapshots snapshots;
    if (paths_m_.empty() || query.until_ns != map.stampNs()) {
        session_.reset();
        return snapshots;
    }
    auto &stats = snapshots.stats;
    const auto window = workspace(map, query);
    stats.in_window = (domain_.lower_m.array() >= window.lower_m.array()).all()
        && (domain_.upper_m.array() <= window.upper_m.array()).all();
    if (!stats.in_window || map.resolutionM() != resolution_m_ || query.half_extent_m != body_m_) {
        session_.reset();
        return snapshots;
    }
    const auto capture = nav::Clock::now();
    auto risks = captureRisks(map, query, domain_);
    stats.capture_ms = Milliseconds(nav::Clock::now() - capture).count();

    // 2. 从同一份格心集合出发，完整重建和状态更新分别包含索引与审计开销。
    auto &warm = snapshots.updated;
    const auto update = [&]() {
        const auto begin = nav::Clock::now();
        warm = advance(map, query, risks, stats);
        if (!warm) {
            session_.reset();
        }
        stats.update_ms = Milliseconds(nav::Clock::now() - begin).count();
        stats.warm_ready = static_cast<bool>(warm);
    };
    if (!cold_first) {
        update();
    }
    const auto begin = nav::Clock::now();
    const auto obstacles = obstaclesFor(map, query, risks);
    const dc::Aabb box{domain_.lower_m, domain_.upper_m};
    auto cold = paths_m_.size() == 1
        ? dc::generate(paths_m_.front(), obstacles, box, nativeOptions())
        : dc::generateMultiSeed(paths_m_, obstacles, box, nativeOptions());
    stats.cold_ready = cold && dc::audit(cold->corridor, obstacles, dc::AuditMode::DualMultiFace);
    stats.cold_ms = Milliseconds(nav::Clock::now() - begin).count();
    if (cold_first) {
        update();
    }
    previous_ = std::move(risks);

    // 3. 对增量发布场用独立完整风险实体复审，比较原轨在新旧构造下的可证性。
    if (stats.cold_ready) {
        snapshots.rebuilt = std::make_shared<const dc::Corridor>(std::move(cold->corridor));
    }
    if (!snapshots.isValid() || (warm && !dc::audit(*warm, obstacles, dc::AuditMode::DualMultiFace))) {
        throw std::runtime_error("incremental map audit mismatch");
    }
    return snapshots;
}

FrameStats Stream::step(const nav::MapView &map, const nav::Query &query, bool cold_first) {
    auto snapshots = fields_.refresh(map, query, cold_first);
    auto &stats = snapshots.stats;
    stats.pieces = pieces_.size();
    if (!stats.in_window) {
        return stats;
    }
    stats.map_clear = std::all_of(pieces_.begin(), pieces_.end(), [&](const auto &piece) {
        return sweep(map, query, piece.controls);
    });
    if (stats.cold_ready) {
        const auto &rebuilt = snapshots.rebuilt;
        stats.cold_clear = std::all_of(pieces_.begin(), pieces_.end(), [&](const auto &piece) {
            const auto proof = prove(rebuilt, piece.controls);
            return proof && proof.field_certified && proof.polytope_certified;
        });
    }
    if (snapshots.updated) {
        compareProofs(snapshots.updated, cold_first, stats);
    }
    if (!stats.isValid()) {
        throw std::runtime_error("cross-frame proof mismatch");
    }
    return stats;
}
}
