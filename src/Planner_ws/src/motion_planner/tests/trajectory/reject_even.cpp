#include <motion_planner/trajectory/nubs_trajectory.hpp>

/** @brief 仅构造四次轨迹，验证次数约束无需调用能量接口就会触发。
 * @return 若错误地允许偶数次构造则返回零，由配置阶段判定回归失败。
 */
int main() {
    [[maybe_unused]] motion_planner::trajectory::NUBSTrajectory<3, 4> trajectory;
    return 0;
}
