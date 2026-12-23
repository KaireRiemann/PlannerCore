#pragma once
#include "global_history_map/block_hash.hpp"
#include <Eigen/Geometry>
#include <functional>

namespace mapping::beams {
using Vec = Eigen::Vector3d;
constexpr double pi = 3.14159265358979323846;
constexpr double radians = pi / 180.;
constexpr int subfaces = 4;
constexpr unsigned full_mask = (1u << subfaces) - 1u;

// 原始方向与量程分离，只有显式 NoReturn 能累计无回波尝试。
enum class Result { Echo, NoReturn, Rejected };
struct Ray {
    Vec origin_m = Vec::Zero();
    Vec direction = Vec::UnitX();
    Result result = Result::Rejected;
    double range_m = 0;
    /** @brief 检查世界系射线单位向量及测距编码。
     * @return 方向无效、距离越界或成功测距缺少距离时返回假。
     */
    bool isValid() const;
};

struct Pose {
    uint64_t stamp_ns = 0;
    Vec position_m = Vec::Zero();
    Eigen::Quaterniond rotation = Eigen::Quaterniond::Identity();
    /** @brief 检查雷达时基、位置与世界系单位四元数。
     * @return 可用于插值时为真。
     */
    bool isValid() const;
};

/** @brief 在两个定位时刻间插值，不外推；相同时刻可直接采样。
 * @param first 前一机体位姿。
 * @param last 后一机体位姿。
 * @param stamp_ns 实际发射时刻（ns）。
 * @param lidar_to_body 雷达到机体的刚体变换（米）。
 * @return 雷达到世界的刚体变换，缺少合法支撑时为空。
 */
std::optional<Eigen::Isometry3d> interpolate(const Pose &first, const Pose &last, uint64_t stamp_ns,
                                             const Eigen::Isometry3d &lidar_to_body);

/** @brief 球坐标投影为带采样原点的世界系射线，无回波没有虚拟终点。
 * @param world_from_lidar 发射时刻的雷达世界位姿（米）。
 * @param theta_cdeg 天顶角（百分之一度）。
 * @param phi_cdeg 方位角（百分之一度）。
 * @param depth_mm 原始毫米测距，零表示无测距。
 * @param trusted 测量质量允许用于评价，拒绝样本只作风险提示。
 * @return 合法角度对应的观测，角度越界时为空。
 */
std::optional<Ray> project(const Eigen::Isometry3d &world_from_lidar, uint16_t theta_cdeg,
                           uint16_t phi_cdeg, uint32_t depth_mm, bool trusted);

struct Surface {
    history::Index cell{};
    int direction = 0;
    double width_m = 0;
    /** @brief 验证六向面与栅格宽度。
     * @return 编码合法且格宽为有限正数时为真。
     */
    bool isValid() const;
    /** @brief 计算从自由格朝未知格的面中心，调用前须验证面。
     * @return 世界系坐标，单位米。
     */
    Vec center() const;
};
struct Evidence {
    unsigned empty_mask = 0;
    unsigned blocked_mask = 0;
    unsigned echo_mask = 0;
    unsigned rejected_mask = 0;
    /** @brief 校验四个子面的覆盖编码，多种测量可以同时存在。
     * @return 所有掩码没有越界置位时为真。
     */
    bool isValid() const;
};

class AngularIndex {
  public:
    using Obstruction = std::function<bool(const Vec &, const Vec &, double)>;
    /** @brief 为已注册射线构建世界方向索引，异常几何拒绝整批。
     * @param samples 拥有本批次射线，移动后不引用外部缓存。
     * @param reference_m 该批次的代表雷达位置（米）。
     */
    AngularIndex(std::vector<Ray> samples, Vec reference_m);

    /** @brief 用角度桶粗筛，再对每束按采样原点精确求交，不更新概率。
     * @param face 目标有向面，沿法向从自由侧入射。
     * @param blind_m 盲区（米）。
     * @param range_m 最大评价距离（米）。
     * @param blocked 只读遮挡检查，参数为世界原点、方向、面距离（米）。
     * @return 四个子面各自的直接证据，缺少采样时各掩码均为空。
     */
    Evidence query(const Surface &face, double blind_m, double range_m,
                   const Obstruction &blocked) const;
    /** @brief 获取本批次的代表位置。
     * @return 世界系雷达位置副本（米）。
     */
    Vec origin() const {
        return reference_;
    }

  private:
    static constexpr int azimuth_bins = 720;
    static constexpr int elevation_bins = azimuth_bins / 2;
    static constexpr double bin_rad = 2 * pi / azimuth_bins;
    std::vector<Ray> rays_;
    Vec reference_;
    double motion_m_ = 0;
    std::vector<int> heads_;
    std::vector<int> next_;
    /** @brief 计算环绕方位角和俯仰角对应的桶。
     * @param unit 世界系单位方向。
     * @return 列号和行号，极点被夹到边界行。
     */
    static Eigen::Vector2i bin(const Vec &unit);
};
} // namespace mapping::beams
