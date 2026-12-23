#include "raycast.hpp"
#include "ray_extent.hpp"
#include <cassert>

#if defined(__x86_64__) && defined(__GNUC__) && !defined(MAPPING_DISABLE_SIMD)
#include <immintrin.h>
#define PACKET_FN __attribute__((target("avx512f,bmi2,popcnt")))
namespace mapping {
/** @brief 检查本进程是否允许使用向量内核，可并发查询。
 * @return CPU 或操作系统不支持所需指令时返回假。
 */
bool simdAvailable() {
    return __builtin_cpu_supports("avx512f") && __builtin_cpu_supports("bmi2") &&
           __builtin_cpu_supports("popcnt");
}

namespace {
using I = __m512i;
using D = __m512d;
using Mask = __mmask8;
using SlotBits = uint64_t;
constexpr size_t Width = sizeof(D) / sizeof(double);
constexpr size_t Window = std::numeric_limits<SlotBits>::digits;
constexpr size_t Dimensions = std::tuple_size<Index>::value;
enum Axis : size_t { X, Y, Z };
constexpr unsigned CoordinateBits = 10; // 最大 63 块 × 16 格，另留一位越界保护。
constexpr unsigned AxisBits = CoordinateBits + 1;
constexpr uint64_t axes = 1ull + (1ull << AxisBits) + (1ull << (2 * AxisBits));
constexpr uint64_t guards = axes << CoordinateBits;
constexpr uint32_t qualified = 1u << CoordinateBits;
constexpr uint32_t cellMask = axes * (N - 1);
constexpr uint32_t blockAxisMask = qualified - N;
constexpr uint32_t tileMask = axes * blockAxisMask;
constexpr double FaceTolerance = 16 * std::numeric_limits<double>::epsilon();
constexpr double FineScale = 0.5;
constexpr Mask FullMask = std::numeric_limits<Mask>::max();
static_assert(N == 16 && Dimensions == 3 && Width == 8, "invalid packed trace geometry");

/** @brief 将世界格索引打包成窗口相对坐标。纯计算可重入。
 * @param grid 世界整数格。
 * @param lower 窗口下界，计算宽度时也可取零。
 * @return 每轴低 10 位为格索引，第 11 位留给越界检测。
 */
uint64_t pack(Index grid, Index lower = {}) {
    uint64_t packed = 0;
    for (size_t axis = 0; axis < Dimensions; ++axis) {
        packed += uint64_t(grid[axis] - lower[axis]) << (AxisBits * axis);
    }
    return packed;
}

/** @brief 生成半开窗口上界的进位检测偏移，可重入。
 * @param window 当前层窗口，单位为格。
 * @return 与打包位置相加时，越过上界的轴置保护位。
 */
uint64_t bias(Box window) {
    return guards - pack(window.hi, window.lo);
}

/** @brief 计算单路轨迹的安全容量，可重入。
 * @param window 非空半开格窗口。
 * @return 各轴格数之和，覆盖单调 DDA 的最大正长度段数。
 */
size_t capacity(Box window) {
    size_t cells = 0;
    for (size_t axis = 0; axis < Dimensions; ++axis) {
        cells += window.hi[axis] - window.lo[axis];
    }
    return cells;
}

template <size_t Size> struct alignas(64) Input {
    std::array<uint64_t, Size> pos{}, stop{}, offset{};
    std::array<std::array<double, Size>, Dimensions> cross{};
    std::array<double, Size> end{};
    SlotBits lanes = 0;
    SlotBits hits = 0;

    /** @brief 校验端点与初始活跃位归属，无副作用。
     * @return 所有命中槽均在活动窗口中时为真。
     */
    bool isValid() const {
        return (hits & ~lanes) == 0;
    }
};

template <size_t Size> struct alignas(64) Directions {
    std::array<std::array<uint64_t, Size>, Dimensions> delta{};
    std::array<std::array<double, Size>, Dimensions> stride{};
};

struct Trace {
    Box win;
    size_t size;
    std::vector<uint32_t> events;

    /** @brief 为每个原序槽独占一段轨迹，整个扫描内复用，限单写者。
     * @param window 本层世界格窗口。
     * @param slots 调度窗口容量，单位为输入点数。
     */
    Trace(Box window, size_t slots) : win(window), size(capacity(window)), events(size * slots) {
    }

    /** @brief 校验一条射线的终止偏移是否仍在其独占段内，可重入。
     * @param slot 本窗口内的原始点序号。
     * @param end_offset 该槽最后一个事件之后的数组下标。
     * @return 空轨迹和恰好填满的轨迹均有效，越界或跨槽返回假。
     */
    bool isValid(size_t slot, size_t end_offset) const {
        const size_t begin = slot * size;
        return begin <= end_offset && end_offset <= begin + size && end_offset <= events.size();
    }
};

template <size_t Size> struct alignas(64) Batch {
    Directions<Size> dir{};
    Input<Size> inner{}, outer{};
    std::array<Extent, Size> small{}, large{};
    size_t count = 0;

    /** @brief 检查本窗口是否可用掩码完整表示，纯查询可重入。
     * @return 有效输入数量在分配容量内时为真。
     */
    bool isValid() const {
        assert(inner.isValid() && outer.isValid());
        return count <= Size && Size <= Window;
    }
};

struct SimdScan {
    RollingBuffer &coarse;
    RollingBuffer &fine;
    const Config &config;
    Point sensor_m;
    const std::vector<Point> &cloud;
    Stats &stats;
    Stats &near;

    /** @brief 检查分层几何和暂存容量，引用仅在单写调用期间有效。
     * @return 格宽有效、点数可编码且原点位于两窗时为真。
     */
    bool isValid() const {
        return config.resolution > 0 && cloud.size() <= RollingBuffer::max_batch_rays &&
               coarse.contains(coarse.grid(sensor_m)) && fine.contains(fine.grid(sensor_m));
    }
};

/** @brief 填入单层起点、裁剪位置及命中掩码，窗外起点不参与该层步进。
 * @param[in,out] input 本窗口独占的层输入。
 * @param slot 原序局部槽号，须小于本窗口容量。
 * @param grid 初始世界格。
 * @param window 该层半开格窗口。
 * @param extent 真实端点判定与裁剪距离（米）。
 */
template <size_t Size>
void initialize(Input<Size> &input, size_t slot, Index grid, Box window, const Extent &extent) {
    if (!inside(window, grid)) {
        return;
    }
    const SlotBits bit = SlotBits{1} << slot;
    input.lanes |= bit;
    input.pos[slot] = pack(grid, window.lo);
    input.end[slot] = extent.end;
    if (extent.hit) {
        input.hits |= bit;
        input.stop[slot] = pack(extent.target, window.lo);
    }
}

/** @brief 为原序槽初始化独立粗细游标。无效点保留空槽，不参与计票。
 * @param[in,out] batch 单写的本批输入，调用前清零。
 * @param slot 点在批内的原始序号。
 * @param[in,out] scan 同一时刻的世界系扫描及统计，全程独占两图。
 * @param endpoint_m 世界系真实回波（米）。
 */
template <size_t Size> void prepare(Batch<Size> &batch, size_t slot, SimdScan &scan, Point endpoint_m) {
    // 同一次归一化供两层裁剪共用，盲区覆盖整条近场路径时仅初始化粗层。
    const auto &config = scan.config;
    const auto &origin = scan.sensor_m;
    Point direction{endpoint_m[X] - origin[X], endpoint_m[Y] - origin[Y], endpoint_m[Z] - origin[Z]};
    const double length_m = std::hypot(direction[X], direction[Y], direction[Z]);
    if (!std::isfinite(length_m) || length_m <= config.blind) {
        return;
    }
    for (auto &component : direction) {
        component /= length_m;
    }
    const double coarse_m = config.resolution;
    const double fine_m = FineScale * coarse_m;
    const auto outer =
        clip(scan.coarse, origin, direction, endpoint_m, length_m, config.range, coarse_m);
    if (outer.end <= config.blind) {
        return;
    }
    ++scan.stats.rays;
    ++scan.stats.simd_rays;
    const auto inner = clip(scan.fine, origin, direction, endpoint_m, length_m, config.range, fine_m);
    const bool has_fine = inner.end > config.blind;
    batch.large[slot] = outer;
    if (has_fine) {
        batch.small[slot] = inner;
        ++scan.near.rays;
        scan.stats.handoffs += inner.end < outer.end;
    }

    // 从负向格面出发时使用行进侧，粗层按自己的格宽计算交点时间。
    Point start;
    for (size_t axis = 0; axis < Dimensions; ++axis) {
        start[axis] = origin[axis] + direction[axis] * config.blind;
    }
    const double start_width_m = has_fine ? fine_m : coarse_m;
    Index child = quantize(start, start_width_m), parent;
    for (size_t axis = 0; axis < Dimensions; ++axis) {
        const int step = (direction[axis] > 0) - (direction[axis] < 0);
        if (step < 0 && start[axis] == child[axis] * start_width_m) {
            --child[axis];
        }
        parent[axis] = has_fine ? parentOf(child[axis]) : child[axis];
        batch.dir.delta[axis][slot] = uint64_t(step) << (AxisBits * axis);
        const double infinity = std::numeric_limits<double>::infinity();
        batch.dir.stride[axis][slot] = step ? fine_m / std::abs(direction[axis]) : infinity;
        const double fine_face_m = (child[axis] + (step > 0)) * fine_m;
        const double coarse_face_m = (parent[axis] + (step > 0)) * coarse_m;
        batch.inner.cross[axis][slot] = step ? (fine_face_m - origin[axis]) / direction[axis] : infinity;
        batch.outer.cross[axis][slot] =
            step ? (coarse_face_m - origin[axis]) / direction[axis] : infinity;
    }

    // 端点与通道无关，提交时始终由原序槽读取。
    initialize(batch.outer, slot, parent, scan.coarse.window(), outer);
    if (has_fine) {
        initialize(batch.inner, slot, child, scan.fine.window(), inner);
    }
}

/** @brief 同时检查八路半开边界，不读写地图。
 * @param position 窗口相对坐标的打包向量。
 * @param upper_bias 各轴上界偏移。
 * @return 各轴均处于范围内的通道掩码。
 */
PACKET_FN inline Mask inside8(I position, I upper_bias) {
    const I test = _mm512_or_si512(position, _mm512_add_epi64(position, upper_bias));
    return _mm512_testn_epi64_mask(test, _mm512_set1_epi64(guards));
}

struct VectorSteps {
    struct AxisMotion {
        I delta;
        D stride;
    };
    std::array<AxisMotion, Dimensions> motion{};

    /** @brief 仅在新分配的通道装入三个轴的有符号步进量与格距（米）。
     * @param source 本批按输入顺序排列的方向信息。
     * @param first 第一个待分配的原始槽。
     * @param vacant 可改写的通道，置位个数不超过剩余槽数。
     */
    template <size_t Size>
    PACKET_FN void fill(const Directions<Size> &source, size_t first, Mask vacant) {
        for (size_t axis = 0; axis < Dimensions; ++axis) {
            auto &state = motion[axis];
            state.delta =
                _mm512_mask_expandloadu_epi64(state.delta, vacant, source.delta[axis].data() + first);
            state.stride =
                _mm512_mask_expandloadu_pd(state.stride, vacant, source.stride[axis].data() + first);
        }
    }
};

struct Cursor {
    I pos{}, stop{}, offset{}, upper_bias{};
    D enter{}, end{}, threshold{};
    D plane_x{}, plane_y{}, plane_z{};
    Mask live = 0;
    Mask hits = 0;

    /** @brief 初始化某一层的窗口常量。可变状态由当前批独占。
     * @param trace 分层轨迹，引用仅用于读取半开窗口。
     * @param min_chord_m 单条射线的有效穿越长度下限（米）。
     */
    PACKET_FN void configure(const Trace &trace, double min_chord_m) {
        upper_bias = _mm512_set1_epi64(bias(trace.win));
        threshold = _mm512_set1_pd(min_chord_m);
    }

    /** @brief 将连续输入展开至空闲通道，同时重置其进入距离和轨迹写位置。
     * @param input 一层的窗口内起点和端点，按原序排列。
     * @param first 输入起始槽。
     * @param vacant 仅包含空闲通道，置位数不得超过剩余输入数。
     * @param blind_m 本帧盲区距离（米）。
     */
    template <size_t Size>
    PACKET_FN void fill(const Input<Size> &input, size_t first, Mask vacant, double blind_m) {
        // expandload 保留继续执行中的通道，新通道按低位到高位依次取输入。
        pos = _mm512_mask_expandloadu_epi64(pos, vacant, input.pos.data() + first);
        stop = _mm512_mask_expandloadu_epi64(stop, vacant, input.stop.data() + first);
        offset = _mm512_mask_expandloadu_epi64(offset, vacant, input.offset.data() + first);
        end = _mm512_mask_expandloadu_pd(end, vacant, input.end.data() + first);
        enter = _mm512_mask_mov_pd(enter, vacant, _mm512_set1_pd(blind_m));
        plane_x = _mm512_mask_expandloadu_pd(plane_x, vacant, input.cross[X].data() + first);
        plane_y = _mm512_mask_expandloadu_pd(plane_y, vacant, input.cross[Y].data() + first);
        plane_z = _mm512_mask_expandloadu_pd(plane_z, vacant, input.cross[Z].data() + first);

        // 标量掩码与坐标使用相同的通道分配，避免端点留在刚退役的通道中。
        const Mask valid = _pdep_u32(input.lanes >> first, vacant);
        hits = (hits & ~vacant) | _pdep_u32(input.hits >> first, vacant);
        const Mask at_target = hits & _mm512_cmpeq_epi64_mask(pos, stop);
        live = (live & ~vacant) | (valid & ~at_target);
    }

    /** @brief 取得各路下一格面距离，不修改游标。
     * @return 相对传感器的射线参数（米），仅活跃通道有效。
     */
    PACKET_FN D next() const {
        return _mm512_min_pd(_mm512_min_pd(plane_x, plane_y), plane_z);
    }

    /** @brief 向互不重叠的私有轨迹写正长度段，单条射线独立判定有效弦长。
     * @param[in,out] trace 批内独占的本层轨迹，偏移属于原序槽。
     * @param exit_m 已裁剪的离开距离（米）。
     * @param enabled 允许写入的非命中通道。
     * @return 实际写入一个事件的通道。
     */
    PACKET_FN Mask emit(Trace &trace, D exit_m, Mask enabled) {
        const Mask write = enabled & _mm512_cmp_pd_mask(exit_m, enter, _CMP_GT_OQ);
        const Mask valid = _mm512_cmp_pd_mask(_mm512_sub_pd(exit_m, enter), threshold, _CMP_GE_OQ);
        const I event = _mm512_mask_or_epi64(pos, valid, pos, _mm512_set1_epi64(qualified));
        _mm512_mask_i64scatter_epi32(trace.events.data(), write, offset, _mm512_cvtepi64_epi32(event),
                                     sizeof(uint32_t));
        offset = _mm512_mask_add_epi64(offset, write, offset, _mm512_set1_epi64(1));
        return write;
    }

    /** @brief 推进一个轴，相同距离的棱角事件共用同一个阈值。
     * @tparam Coarse 为真时使用两倍细格步长。
     * @param[in,out] plane 此轴下一面距离（米）。
     * @param limit_m 含并轴容差的上界（米）。
     * @param moving 参与本次步进的通道。
     * @param motion 此轴的方向增量与距离。
     */
    template <bool Coarse>
    PACKET_FN void advanceAxis(D &plane, D limit_m, Mask moving, const VectorSteps::AxisMotion &motion) {
        const Mask move = moving & _mm512_cmp_pd_mask(plane, limit_m, _CMP_LE_OQ);
        D stride = motion.stride;
        if constexpr (Coarse) {
            stride = _mm512_add_pd(stride, stride);
        }
        plane = _mm512_mask_add_pd(plane, move, plane, stride);
        pos = _mm512_mask_add_epi64(pos, move, pos, motion.delta);
    }

    /** @brief 同时跨越相交格面，随后统一检查窗口和真实端点。
     * @tparam Coarse 是否为父层。
     * @param exit_m 未裁剪的跨面距离（米）。
     * @param moving 未达到裁剪末端且需要跨面的通道。
     * @param steps 当前各路步进向量。
     */
    template <bool Coarse> PACKET_FN void advance(D exit_m, Mask moving, const VectorSteps &steps) {
        const D scale = _mm512_max_pd(_mm512_set1_pd(1.), _mm512_abs_pd(exit_m));
        const D epsilon = _mm512_mul_pd(_mm512_set1_pd(FaceTolerance), scale);
        const D limit = _mm512_add_pd(exit_m, epsilon);
        advanceAxis<Coarse>(plane_x, limit, moving, steps.motion[X]);
        advanceAxis<Coarse>(plane_y, limit, moving, steps.motion[Y]);
        advanceAxis<Coarse>(plane_z, limit, moving, steps.motion[Z]);

        enter = _mm512_mask_mov_pd(enter, moving, exit_m);
        const Mask at_target = hits & _mm512_cmpeq_epi64_mask(pos, stop);
        live &= inside8(pos, upper_bias) & ~at_target;
    }
};

struct Traversal {
    Cursor child{}, parent{};
    VectorSteps steps{};
    I shift{}, upper{};

    /** @brief 建立细窗在父层中的相对位置以及各层独立的有效长度阈值。
     * @param small 近场细层轨迹。
     * @param large 粗层轨迹，须完整包围细窗。
     * @param config 当前帧有效地图参数。
     */
    PACKET_FN void configure(const Trace &small, const Trace &large, const Config &config) {
        const double fraction = config.observation_frames ? config.min_chord_fraction : 0.;
        child.configure(small, config.resolution * FineScale * fraction);
        parent.configure(large, config.resolution * fraction);

        // 两窗均按整块对齐，负坐标下也能精确除以二。
        Box projected = small.win;
        for (size_t axis = 0; axis < Dimensions; ++axis) {
            projected.lo[axis] /= 2;
            projected.hi[axis] /= 2;
        }
        shift = _mm512_set1_epi64(pack(projected.lo, large.win.lo));
        upper = _mm512_set1_epi64(bias(projected));
    }

    /** @brief 执行细步，返回触发父面事件的通道，三轴同穿仍只投一次。
     * @param[in,out] small 细层私有轨迹。
     * @return 索引次低位翻转的通道掩码，裁剪停止时不产生事件。
     */
    PACKET_FN Mask stepFine(Trace &small) {
        const D next = child.next();
        child.emit(small, _mm512_min_pd(next, child.end), child.live);
        child.live &= _mm512_cmp_pd_mask(next, child.end, _CMP_LT_OQ);
        const I previous = child.pos;
        child.advance<false>(next, child.live, steps);
        return _mm512_test_epi64_mask(_mm512_xor_si512(previous, child.pos),
                                      _mm512_set1_epi64(2 * axes));
    }

    /** @brief 合并同一向量轮次中的父面事件和独立粗步，不重算格面交点。
     * @param[in,out] large 仅当前批可写的粗层轨迹。
     * @param crossed 此轮经过父面的近场通道。
     * @param tail 本轮开始前已完成近场的粗层通道，与 crossed 互斥。
     * @return 细窗覆盖范围内实际提交的父格穿越数。
     */
    PACKET_FN unsigned stepParent(Trace &large, Mask crossed, Mask tail) {
        const D exit_m = parent.next();
        const Mask update = crossed & parent.live & _mm512_cmp_pd_mask(exit_m, child.end, _CMP_LT_OQ);
        const Mask write = parent.emit(large, _mm512_min_pd(exit_m, parent.end), update | tail);
        const Mask within = inside8(_mm512_sub_epi64(parent.pos, shift), upper);

        // 细步已推进一次父格的通道，本轮不能再走粗层尾段。
        const Mask continuing = _mm512_cmp_pd_mask(exit_m, parent.end, _CMP_LT_OQ);
        parent.live &= ~tail | continuing;
        parent.advance<true>(exit_m, update | (tail & continuing), steps);
        return __builtin_popcount(write & (update | within));
    }
};

/** @brief 固定八路基线，整批完成细步后再统一排空粗步。
 * @param[in,out] batch 批次独占的初始状态，返回时偏移指向各槽的轨迹末尾。
 * @param[in,out] small 细格轨迹缓冲。
 * @param[in,out] large 粗格轨迹缓冲。
 * @param[in,out] scan 当前帧与计数器，单线程调用。
 */
PACKET_FN void traverse(Batch<Width> &batch, Trace &small, Trace &large, SimdScan &scan) {
    Traversal state;
    state.configure(small, large, scan.config);
    state.steps.fill(batch.dir, 0, FullMask);
    state.child.fill(batch.inner, 0, FullMask, scan.config.blind);
    state.parent.fill(batch.outer, 0, FullMask, scan.config.blind);

    // 近场由细格跨面触发父格，之后仅排空各自剩余的父格。
    auto &stats = scan.stats;
    while (state.child.live) {
        stats.simd_slots += Width;
        stats.simd_active += __builtin_popcount(state.child.live);
        const Mask crossed = state.stepFine(small);
        stats.near_parent_passes += state.stepParent(large, crossed, 0);
    }
    while (state.parent.live) {
        stats.simd_slots += Width;
        stats.simd_active += __builtin_popcount(state.parent.live);
        stats.near_parent_passes += state.stepParent(large, 0, state.parent.live);
    }
    _mm512_store_epi64(batch.inner.offset.data(), state.child.offset);
    _mm512_store_epi64(batch.outer.offset.data(), state.parent.offset);
}

struct Scheduler {
    Traversal state{};
    I owner{}; // 物理通道到窗口内输入序号的映射，仅在通道活跃时有效。
    size_t next_slot = 0;

    /** @brief 查询仍需处理细格或粗格的通道，结果只对本次调度有效。
     * @return 两层活跃位的并集，零表示当前八路都已完成。
     */
    PACKET_FN Mask busy() const {
        return state.child.live | state.parent.live;
    }

    /** @brief 在下一轮前从窗口头顺序补位，空点不强占步进轮次。
     * @param batch 输入顺序的射线，槽号在整个窗口中固定。
     * @param blind_m 传感器盲区距离（米）。
     * @return 与未完成射线并行执行的新有效通道数，初装或全部已空不计入。
     */
    PACKET_FN size_t refill(const Batch<Window> &batch, double blind_m) {
        const Mask previous = busy();
        const Mask vacant = FullMask ^ previous;
        const size_t admitted = std::min<size_t>(__builtin_popcount(vacant), batch.count - next_slot);
        // 末批只向最低的 admitted 个空位展开，空位掩码可不连续。
        const Mask selected = _pdep_u32((1u << admitted) - 1, vacant);
        const I sequence =
            _mm512_add_epi64(_mm512_set1_epi64(next_slot), _mm512_set_epi64(7, 6, 5, 4, 3, 2, 1, 0));
        owner = _mm512_mask_expand_epi64(owner, selected, sequence);
        state.steps.fill(batch.dir, next_slot, selected);
        state.child.fill(batch.inner, next_slot, selected, blind_m);
        state.parent.fill(batch.outer, next_slot, selected, blind_m);
        next_slot += admitted;
        return previous ? __builtin_popcount(busy() & selected) : 0;
    }

    /** @brief 执行混合步进，退休时按原始槽号保存粗细两条轨迹的末偏移。
     * @param[in,out] batch 原序窗口，仍在运行的槽绝不被覆盖。
     * @param[in,out] small 细格独占轨迹。
     * @param[in,out] large 父格独占轨迹。
     * @param[in,out] stats 当前帧向量统计。
     */
    PACKET_FN void step(Batch<Window> &batch, Trace &small, Trace &large, Stats &stats) {
        const Mask running = busy();
        stats.simd_active += __builtin_popcount(running);
        stats.simd_slots += Width;

        // 必须在细步前拍下尾段掩码，避免刚出窗的射线同轮多走一步。
        const Mask tail = state.parent.live & ~state.child.live;
        const Mask crossed = state.child.live ? state.stepFine(small) : 0;
        stats.near_parent_passes += state.stepParent(large, crossed, tail);

        // 只退役两层都完成的通道。没有 DDA 步的命中或无效点保留初始偏移。
        const Mask retired = running & ~busy();
        if (retired) {
            _mm512_mask_i64scatter_epi64(batch.inner.offset.data(), retired, owner, state.child.offset,
                                         sizeof(uint64_t));
            _mm512_mask_i64scatter_epi64(batch.outer.offset.data(), retired, owner, state.parent.offset,
                                         sizeof(uint64_t));
        }
    }
};

/** @brief 滚动补位至有界窗口耗尽，结束时所有轨迹按输入槽号可读。
 * @param[in,out] batch 最多一个位掩码宽度的原序输入及末偏移。
 * @param[in,out] small 细层私有事件数组。
 * @param[in,out] large 粗层私有事件数组。
 * @param[in,out] scan 帧内独占统计与配置。
 */
PACKET_FN void traverse(Batch<Window> &batch, Trace &small, Trace &large, SimdScan &scan) {
    Scheduler scheduler;
    scheduler.state.configure(small, large, scan.config);

    // 每次填充消耗至少一个输入；每次步进使活跃射线跨面或退出，末尾不读下一窗口。
    while (scheduler.next_slot < batch.count || scheduler.busy()) {
        while (scheduler.next_slot < batch.count && scheduler.busy() != FullMask) {
            scan.stats.simd_refills += scheduler.refill(batch, scan.config.blind);
        }
        if (scheduler.busy()) {
            scheduler.step(batch, small, large, scan.stats);
        }
    }
}

/** @brief 每个窗口拥有独立的输入槽和轨迹，完成后按原序交给调用方。
 * @tparam Size 固定批宽或动态调度窗口长度。
 * @tparam Commit 同步提交函数，不得留存轨迹视图。
 * @param[in,out] scan 当前帧独占上下文。
 * @param commit 顺序消费一条已完成的射线及其两层轨迹。
 */
template <size_t Size, class Commit> void runWindows(SimdScan &scan, Commit commit) {
    Trace small(scan.fine.window(), Size);
    Trace large(scan.coarse.window(), Size);
    const size_t event_bytes = (small.events.capacity() + large.events.capacity()) * sizeof(uint32_t);
    scan.stats.scratch_bytes += event_bytes + sizeof(Batch<Size>);

    for (size_t base = 0; base < scan.cloud.size(); base += Size) {
        // 各轨迹起点按原始局部序号分配，与复用的物理通道无关。
        Batch<Size> batch;
        batch.count = std::min(Size, scan.cloud.size() - base);
        for (size_t slot = 0; slot < batch.count; ++slot) {
            batch.inner.offset[slot] = slot * small.size;
            batch.outer.offset[slot] = slot * large.size;
            prepare(batch, slot, scan, scan.cloud[base + slot]);
        }
        if (!batch.isValid()) {
            throw std::logic_error("invalid SIMD window");
        }

        // 保留原八点输入包统计口径。调度工作量另由 active 和 slots 度量。
        scan.stats.simd_packets += (batch.count + Width - 1) / Width;
        traverse(batch, small, large, scan);
        for (size_t slot = 0; slot < batch.count; ++slot) {
            commit(scan.cloud[base + slot], batch, slot, small, large);
        }
    }
}
} // namespace
/** @brief 按射线原序合并私有轨迹，同一块仅查询一次，须独占当前层。
 * @param events 借用本批轨迹首地址，非空且有效至本次调用返回。
 * @param count 已写入的正长度事件数，事件编码由当前层窗口确定。
 * @param[in,out] stats 当前层的访问与块切换统计。
 */
PACKET_FN void RollingBuffer::stageTrace(const uint32_t *events, size_t count, Stats &stats) {
    stats.visits += count;
    uint32_t last = 0;
    VoteTile *tile = nullptr;
    for (size_t index = 0; index < count; ++index) {
        const uint32_t event = events[index];
        const uint32_t block = event & tileMask;
        if (!tile || last != block) {
            ++stats.block_runs;
            last = block;

            // 按当前层坐标解码块原点，复用环槽缓存。
            Index origin = win.lo;
            for (size_t axis = 0; axis < Dimensions; ++axis) {
                origin[axis] += static_cast<int>((block >> (axis * AxisBits)) & blockAxisMask);
            }
            const auto key = relative(origin);
            tile = staging[key];
            if (!tile) {
                tile = &activateVotes(key, origin);
            }
        }

        // 保留不同射线的布尔穿越并集和独立 miss 计数。
        const int cell = _pext_u32(event, cellMask);
        auto &word = tile->cells[cell];
        if (!word) {
            tile->mark(cell);
        }
        word += !(word & Hit);
        word |= Passed | (event & qualified ? Qualified : 0u);
    }
}

/** @brief 以固定批次或动态补位方式生成有界轨迹，按采样点原序合并。
 * @param[in,out] coarse 当前帧粗层，窗口已绑定，调用期间单写。
 * @param[in,out] fine 同一采样帧的细层，世界原点相同且格宽为一半。
 * @param config 已校验的地图配置，调用方已确认硬件支持。
 * @param sensor_m 世界系传感器原点（米）。
 * @param cloud 世界系端点（米），仅借用至返回。
 * @param[in,out] stats 粗层和调度统计。
 * @param[in,out] near 细层统计。
 */
void castSimd(RollingBuffer &coarse, RollingBuffer &fine, const Config &config, Point sensor_m,
              const std::vector<Point> &cloud, Stats &stats, Stats &near) {
    if (cloud.empty()) {
        return;
    }
    SimdScan scan{coarse, fine, config, sensor_m, cloud, stats, near};
    if (!scan.isValid()) {
        throw std::invalid_argument("invalid SIMD geometry or scan length");
    }

    // 单写者严格按输入顺序登记端点，首个亚体素样本和命中前 miss 数都不能重排。
    const auto commit = [&](const Point &point, const auto &batch, size_t slot, const Trace &small,
                            const Trace &large) {
        if (batch.large[slot].hit) {
            coarse.stageHit(batch.large[slot].target, point, 0, stats);
            ++stats.hits;
        }
        if (batch.small[slot].hit) {
            fine.stageHit(batch.small[slot].target, point, 0, near);
            ++near.hits;
        }
        assert(small.isValid(slot, batch.inner.offset[slot]));
        assert(large.isValid(slot, batch.outer.offset[slot]));
        const auto fine_start = slot * small.size;
        const auto coarse_start = slot * large.size;
        fine.stageTrace(small.events.data() + fine_start, batch.inner.offset[slot] - fine_start, near);
        coarse.stageTrace(large.events.data() + coarse_start, batch.outer.offset[slot] - coarse_start,
                          stats);
    };

    if (config.ray_updates == RayUpdates::SimdRefill) {
        runWindows<Window>(scan, commit);
        return;
    }
    runWindows<Width>(scan, commit);
}
} // namespace mapping
#else
namespace mapping {
/** @brief 查询不含向量指令的构建能力，可重入。
 * @return 恒为假，由上层分派至标量块路径。
 */
bool simdAvailable() {
    return false;
}
void castSimd(RollingBuffer &, RollingBuffer &, const Config &, Point, const std::vector<Point> &,
              Stats &, Stats &) {
    throw std::logic_error("SIMD disabled");
}
} // namespace mapping
#endif
