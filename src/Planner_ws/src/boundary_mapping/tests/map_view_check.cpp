#include <boundary_mapping/map_view.hpp>
#include "map_manager/map_manager.hpp"
#include "geometry/inscribed_ellipsoid.hpp"

#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
using namespace mapping::planning;
const mapping::Point origin_m{0.5, 0.5, 0.5};
const mapping::Point background_m{6.5, 0.5, 0.5};
const Position start_m{1.5, 0.5, 0.5};
const Position end_m{4.5, 0.5, 0.5};
constexpr std::uint64_t stamp_ns = 100;
constexpr std::uint64_t age_ns = 10;
const Query fresh{stamp_ns, age_ns, 0.1};

/** @brief 即使在 Release 下也保留回归断言。
 * @param condition 必须满足的条件。
 * @param reason 静态错误描述，调用期间非空且不转移所有权。
 */
void require(bool condition, const char *reason) {
    if (!condition) {
        throw std::runtime_error(reason);
    }
}

/** @brief 构造一米栅格的小型内存测试配置。
 * @return 覆盖负坐标与滑窗换入的有效配置。
 */
mapping::Config testConfig() {
    mapping::Config config;
    config.resolution = 1;
    config.blind = 0;
    config.blocks = {3, 3, 3};
    return config;
}

/** @brief 验证离散边界、机体外扩、时效以及折线走廊。
 * @param view 仅 x 轴单行有实测空闲的静态场景。
 */
void checkSpace(const MapView &view) {
    // 负坐标向下取整，窗口最大端排除。
    const GridIndex expected{-1, 0, 0};
    require(view.locate({-0.01, 0, 0}) == expected, "negative grid");
    require(!view.locate(view.bounds().upper_m), "exclusive upper bound");
    require(view.center(expected) == Position(-0.5, 0.5, 0.5), "center");
    require(!view.locate(Position::Constant(std::numeric_limits<double>::infinity())), "inf");

    // 边接触未观测的相邻格，即使中心线安全也不能授权。
    require(view.checkSegment(start_m, end_m, fresh) == Verdict::Clear, "line");
    const Query touching{stamp_ns, age_ns, 0.5};
    require(view.checkSegment(start_m, end_m, touching) == Verdict::Indeterminate, "touch");
    // 凸域必须保留种子、排除未知格，并在证据过期时拒绝复用。
    const auto region = view.inflatePolytope(start_m, end_m, 1.0, fresh);
    require(region && region->contains(start_m) && region->contains(end_m) &&
            !region->contains(start_m + Position::UnitY()) && view.certifies(*region, fresh), "polytope");
    require(!view.certifies(*region, {stamp_ns + age_ns + 1, age_ns, 0.1}), "expired polytope");
    require(!view.inflatePolytope(start_m, end_m, 1.0, touching), "touching polytope");

    // 比单行证据更宽的扩张请求应被裁剪，不能吞掉未知邻格。
    const auto box = view.inflateSeed(start_m, end_m, 1.0, fresh);
    require(box && box->upper_m.y() > start_m.y() && box->upper_m.y() < 1.0 &&
            view.checkRegion(*box, fresh) == Verdict::Clear, "adaptive corridor");
    require(!view.inflateSeed(start_m, end_m, 1.0, touching), "unverified seed");
    const Query expired{stamp_ns + age_ns + 1, age_ns, 0};
    require(view.inspect({1, 0, 0}, expired) == Cell::Expired, "static expiry");
    require(view.corridor({start_m, end_m}, 0.1, fresh).has_value(), "corridor");
    require(!view.corridor({start_m, end_m}, 0.5, fresh), "corridor outside");
}

/** @brief 验证五次曲线的真实采样碰撞与仅控制点越界的区别。
 * @param view 单行空闲、末格命中的观测版本。
 */
void checkCurve(const MapView &view) {
    BezierPiece curve;
    curve.fill(start_m);
    constexpr auto inner = quintic_degree / 2;
    curve[inner].y() = 1.2;
    require(view.checkMotion(curve, fresh, 0) == Verdict::Indeterminate, "split budget");
    require(view.checkMotion(curve, fresh, 8) == Verdict::Clear, "subdivision");

    // 七次同样只凭曲线上见证拒绝，预算耗尽不得放行。
    SepticPiece septic;
    septic.fill(start_m);
    constexpr auto middle = septic_degree / 2;
    septic[middle].y() = 1.2;
    require(view.checkMotion(septic, fresh, 0) == Verdict::Indeterminate, "septic budget");
    require(view.checkMotion(septic, fresh, 8) == Verdict::Clear, "septic subdivision");
    septic.fill(Position{6.5, 0.5, 0.5});
    require(view.checkMotion(septic, fresh, 8) == Verdict::Blocked, "septic hit");

    // 两个端点都安全，曲线中点位于新命中格内部。
    curve.fill(Position{6.8, 0.5, 0.5});
    curve.front() = start_m;
    curve.back() = start_m;
    require(view.checkMotion(curve, fresh, 8) == Verdict::Blocked, "interior hit");
}

/** @brief 斜穿两排格，外包盒含未知角，验证斜面、严格内接椭球及旧域失效。 */
void checkOblique() {
    mapping::Mapper mapper(testConfig(), ":memory:", "oblique");
    const mapping::Point diagonal_m{6.5, 2.5, 0.5};
    mapper.integrate(origin_m, {background_m, diagonal_m, background_m, diagonal_m}, stamp_ns);
    const MapView map(mapper);
    const Position target{4.5, 1.5, 0.5};
    require(map.checkRegion({start_m, target}, fresh) != Verdict::Clear, "fixture includes unknown");
    const auto region = map.inflatePolytope(start_m, target, 1.0, fresh, 2);
    require(region && map.certifies(*region, fresh) && region->contains(target) &&
            region->contains(start_m), "oblique seed");

    // 复核完整椭球支撑，不能仅检查中心。切面必须至少包含一个非轴向面。
    const Position middle = (start_m + target) / 2;
    const auto shape = ciri::maximizeVolume(*region, middle);
    require(shape && shape->isValid(), "invalid ellipsoid");
    bool diagonal = false;
    for (const auto &plane : region->cuts) {
        const double radius_m = (shape->shape_m.transpose() * plane.normal).norm();
        require(plane.normal.dot(shape->center_m) + radius_m < plane.limit_m, "ellipsoid escaped");
        diagonal = diagonal || plane.normal.cwiseAbs().maxCoeff() < 1;
    }
    require(diagonal, "no separating slant");
    mapper.integrate(origin_m, {{3.5, 1.5, 0.5}}, stamp_ns + 1);
    const MapView changed(mapper, &map);
    require(!changed.certifies(*region, {stamp_ns + 1, age_ns, 0.1}), "stale corridor");
}

/** @brief 验证滑窗复用、先验恢复和快照独立性。 */
void checkHistory() {
    mapping::Mapper mapper(testConfig(), ":memory:", "history");
    mapper.integrate(origin_m, {background_m, background_m}, stamp_ns);
    const MapView original(mapper);
    checkSpace(original);
    checkCurve(original);

    // 移出再移回，历史仍空闲但不能借用换出前的穿越票。
    mapper.integrate({80, 0, 0}, {}, stamp_ns + 1);
    mapper.integrate(origin_m, {}, stamp_ns + 2);
    const MapView restored(mapper);
    const Query current{stamp_ns + 2, age_ns, 0};
    require(restored.revision() > original.revision(), "revision");
    require(restored.inspect({1, 0, 0}, current) == Cell::Unverified, "prior");
    require(original.checkSegment(start_m, end_m, fresh) == Verdict::Clear, "stable copy");
}

/** @brief 静态模式仅跨连续帧保留原实测时间，新命中或滑出窗口必须立即撤销。 */
void checkStaticEvidence() {
    auto config = testConfig();
    config.observation_frames = 1;
    mapping::Mapper mapper(config, ":memory:", "static");
    mapper.integrate(origin_m, std::vector<mapping::Point>(10, background_m), stamp_ns);
    const MapView first(mapper);
    mapper.integrate(origin_m, {}, stamp_ns + 1);
    const MapView current(mapper);
    const MapView retained(mapper, &first);
    const Query next{stamp_ns + 1, age_ns, 0};
    const Query expired{stamp_ns + age_ns + 1, age_ns, 0};
    require(current.inspect({3, 0, 0}, next) == Cell::Unverified, "default evidence ring");
    require(retained.inspect({3, 0, 0}, next) == Cell::Free, "retained measurement");
    require(retained.inspect({3, 0, 0}, expired) == Cell::Expired, "timestamp refreshed");

    // 命中优先级不受旧的强空闲概率影响，滑出后再载入的先验不能继承时刻。
    mapper.integrate(origin_m, {{3.5, 0.5, 0.5}}, stamp_ns + 2);
    const MapView changed(mapper, &retained);
    require(changed.inspect({3, 0, 0}, {stamp_ns + 2, age_ns, 0}) == Cell::RecentHit, "stale free");
    mapper.integrate({80, 0, 0}, {}, stamp_ns + 3);
    const MapView away(mapper, &changed);
    mapper.integrate(origin_m, {}, stamp_ns + 4);
    const MapView restored(mapper, &away);
    require(restored.inspect({1, 0, 0}, {stamp_ns + 4, age_ns, 0}) != Cell::Free, "restored prior");
}

/** @brief 静态森林中穿越票不能擦除同格的细枝，默认模式和断帧仍按本次证据分类。 */
void checkRetainedHit() {
    auto config = testConfig();
    config.observation_frames = 1;
    mapping::Mapper mapper(config, ":memory:", "static_hits");
    const std::vector<mapping::Point> clear(10, background_m);
    mapper.integrate(origin_m, clear, stamp_ns);
    const MapView before(mapper);
    mapper.integrate(origin_m, {{3.5, 0.5, 0.5}}, stamp_ns + 1);
    const MapView hit(mapper, &before);
    const mapping::planning::Box area{start_m, end_m};
    const Query future{stamp_ns + 3, age_ns, 0};
    require(!hit.preserves(before, area, future), "new hit retained certificate");

    // 比较同一帧、同一世界格的普通快照和静态保守快照，底图不受读取顺序影响。
    mapper.integrate(origin_m, clear, stamp_ns + 2);
    const MapView normal(mapper, &hit);
    const MapView retained(mapper, &hit, StaticHold::Disabled, true);
    const Query current{stamp_ns + 2, age_ns, 0};
    require(normal.mayOpen(hit, area), "opening not reported");
    require(retained.preserves(hit, area, future), "unchanged static evidence");
    require(!retained.preserves(before, area, future), "unrelated source");
    require(normal.inspect({3, 0, 0}, current) == Cell::Free, "default hit retention");
    require(retained.checkSegment(start_m, end_m, current) == Verdict::Blocked, "static hit lost");

    // 不允许跨遗漏版本复制体素证据。
    mapper.integrate(origin_m, clear, stamp_ns + 3);
    const MapView gap(mapper, &hit, StaticHold::Disabled, true);
    require(!gap.preserves(hit, area, future), "certificate crossed gap");
    require(gap.inspect({3, 0, 0}, {stamp_ns + 3, age_ns, 0}) == Cell::Free, "hit crossed gap");
}

/** @brief 静态近场仅暂停已经证实的连续近场格老化，不能复活远处或未知格。 */
void checkStaticHold() {
    auto config = testConfig();
    config.observation_frames = 1;
    mapping::Mapper mapper(config, ":memory:", "near_hold");
    constexpr auto mode = StaticHold::SensorNeighborhood;
    mapper.integrate(origin_m, std::vector<mapping::Point>(10, background_m), stamp_ns);
    const MapView first(mapper, nullptr, mode);

    // 跨过证据有效期后，检查真实近场、远场、未来使用时刻三种情况。
    const auto later_ns = stamp_ns + 2 * age_ns;
    mapper.integrate(origin_m, {}, later_ns);
    const MapView hovered(mapper, &first, mode);
    const Query current{later_ns, age_ns, 0};
    require(hovered.inspect({1, 0, 0}, current) == Cell::Free, "lost static launch point");
    require(hovered.inspect({3, 0, 0}, current) == Cell::Expired, "held distant cell");
    require(hovered.inspect({1, 1, 0}, current) != Cell::Free, "invented clear cell");
    require(hovered.inspect({1, 0, 0}, {later_ns + age_ns + 1, age_ns, 0}) == Cell::Expired, "future use");

    // 新进入近场的旧格不能恢复，离开近场立刻回到原始时间。
    mapper.integrate({3.5, 0.5, 0.5}, {}, later_ns + 1);
    const MapView moved(mapper, &hovered, mode);
    const Query shifted{later_ns + 1, age_ns, 0};
    require(!moved.preserves(hovered, {start_m, end_m}, shifted), "expired hold kept certificate");
    require(moved.inspect({3, 0, 0}, shifted) == Cell::Expired, "revived stale cell");
    require(moved.inspect({1, 0, 0}, shifted) == Cell::Expired, "age leaked after departure");
    mapper.integrate(origin_m, {{1.5, 0.5, 0.5}}, later_ns + 2);
    const MapView changed(mapper, &moved, mode);
    require(changed.inspect({1, 0, 0}, {later_ns + 2, age_ns, 0}) == Cell::RecentHit, "masked near hit");
}

/** @brief 确认强空闲后的新命中立即阻挡，并且细层不完整时不能通行。 */
void checkHits() {
    for (bool fine : {false, true}) {
        auto config = testConfig();
        config.fine_grid = fine;
        mapping::Mapper mapper(config, ":memory:", "hits");
        mapper.integrate(origin_m, std::vector<mapping::Point>(10, background_m), stamp_ns);
        const MapView before(mapper);
        if (fine) {
            require(before.checkSegment(start_m, end_m, fresh) != Verdict::Clear, "fine unknown");
        }

        // 同帧有穿越与命中，单次命中仍不足以改变饱和空闲概率。
        mapper.integrate(origin_m, {background_m, {3.5, 0.5, 0.5}}, stamp_ns + 1);
        const MapView after(mapper);
        const Query current{stamp_ns + 1, age_ns, 0};
        require(mapper.local({3, 0, 0}) == mapping::State::Free, "fixture");
        require(after.checkSegment(start_m, end_m, current) == Verdict::Blocked, "hit priority");
    }
}
} // namespace

/** @brief 执行只读规划地图的无 ROS 回归。
 * @return 全部通过为零，任一断言异常返回非零。
 */
int main() {
    try {
        checkOblique();
        checkHistory();
        checkHits();
        checkStaticEvidence();
        checkRetainedHit();
        checkStaticHold();
    } catch (const std::exception &error) {
        std::cerr << error.what() << std::endl;
        return 1;
    }
    return 0;
}
