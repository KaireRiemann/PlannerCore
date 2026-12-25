"""双模型交互滤波与几何记忆，估计只用已关联的真实观测。"""
import math

import numpy as np

from perdictor.core.evidence import Evidence
from perdictor.core.tracking import NS_PER_S
from perdictor.frontend.geometry import MIN_FIT
from perdictor.frontend.tracks import Filter
from perdictor.frontend.types import Detection, Settings, PLANAR, POSITION, STATE_SIZE, VELOCITY, XYZ, Z

CV, BRAKE = range(2)
MODES = 2
BRAKE_TAU_S = .32
SWITCH_TAU_S = .7
CV_PRIOR = .65
PROBABILITY_FLOOR = 1e-5
BRAKE_NOISE_RATIO = .55
GEOMETRY_WEIGHT = .7


def propagate(elapsed_s: float) -> np.ndarray:
    """@brief 计算匀速和指数制动下速度对位移的积分时间。
    @param elapsed_s 自上次实测起的非负时长（秒）。
    @return 按模型排列的等效传播秒数。
    """
    braking_s = -BRAKE_TAU_S * math.expm1(-elapsed_s / BRAKE_TAU_S)
    return np.array([elapsed_s, braking_s])


class Interaction:
    def __init__(self, initial: Filter):
        """@brief 从同一个初始化先验复制两个独立高斯状态。
        @param initial 刚起跟的世界系位置速度滤波器，只在构造期读取。
        """
        self.states = np.stack([initial.state] * MODES)
        self.cov = np.stack([initial.cov] * MODES)
        self.nominal = np.array([CV_PRIOR, 1 - CV_PRIOR])
        self.weights = self.nominal.copy()

    def mix(self, elapsed_s: float):
        """@brief 依模型转移概率混合均值、协方差及模型间均值离散项。
        @param elapsed_s 两次有效观测间秒数，严格为正。
        """
        stay = math.exp(-elapsed_s / SWITCH_TAU_S)
        transition = stay * np.eye(MODES) + (1 - stay) * self.nominal
        joint = self.weights[:, None] * transition
        self.weights = joint.sum(axis=0)
        conditional = (joint / self.weights).T
        mixed = conditional @ self.states

        # 目标模型为首维，保留不同运动预测造成的额外不确定度。
        delta = self.states[None, :, :] - mixed[:, None, :]
        spread = delta[..., None] * delta[..., None, :]
        self.cov = (conditional[:, :, None, None] * (self.cov[None] + spread)).sum(axis=1)
        self.states = mixed

    def project(self, elapsed_s: float) -> np.ndarray:
        """@brief 对上次后验做只读外推，避免缺测时重复传播。
        @param elapsed_s 距末次实测的秒数。
        @return 两个候选世界系中心（米）。
        """
        return self.states[:, POSITION] + self.states[:, VELOCITY] * propagate(elapsed_s)[:, None]

    def update(self, elapsed_s: float, item: Detection, cfg: Settings):
        """@brief 交互后按各自运动方程传播，以位置创新更新似然和协方差。
        @param elapsed_s 当前与末次实测相差的秒数，严格为正。
        @param item 已关联的世界系检测，单位米。
        @param cfg 已验证的滤波参数。
        """
        self.mix(elapsed_s)
        identity = np.eye(XYZ)
        transition = np.stack([np.eye(STATE_SIZE)] * MODES)
        transition[:, POSITION, VELOCITY] = propagate(elapsed_s)[:, None, None] * identity
        transition[BRAKE, VELOCITY, VELOCITY] *= math.exp(-elapsed_s / BRAKE_TAU_S)
        injection = np.vstack([identity * elapsed_s ** 2 / 2, identity * elapsed_s])
        noise = cfg.acceleration_std_m_s2 ** 2 * (injection @ injection.T)
        predicted = transition @ self.cov @ transition.transpose(0, 2, 1)
        predicted += np.stack([noise, BRAKE_NOISE_RATIO ** 2 * noise])
        state = (transition @ self.states[..., None]).squeeze(-1)

        # 高度方向仅有部分可见面，稀疏回波的中心误差随点数增大而减小。
        scale = max(item.noise_scale, cfg.birth_points / len(item.points_m))
        measurement = identity * cfg.center_std_m ** 2
        if not item.sphere:
            measurement[Z, Z] = cfg.vertical_std_m ** 2
        measurement *= scale ** 2
        innovation = predicted[:, POSITION, POSITION] + measurement
        delta = item.center_m - state[:, POSITION]
        gain = np.linalg.solve(innovation, predicted[:, POSITION, :]).transpose(0, 2, 1)
        self.states = state + (gain @ delta[..., None]).squeeze(-1)
        speed = np.linalg.norm(self.states[:, VELOCITY], axis=1)
        self.states[:, VELOCITY] /= np.maximum(1., speed / cfg.speed_limit_m_s)[:, None]

        # Joseph 形式维护正定性，以相对对数似然避免长时间失联后的概率下溢。
        residual = np.eye(STATE_SIZE) - gain @ np.eye(STATE_SIZE)[POSITION]
        self.cov = residual @ predicted @ residual.transpose(0, 2, 1) + gain @ measurement @ gain.transpose(0, 2, 1)
        whitened = np.linalg.solve(innovation, delta[..., None]).squeeze(-1)
        _, log_volume = np.linalg.slogdet(innovation)
        energy = np.sum(delta * whitened, axis=1) + log_volume
        likelihood = np.exp((energy.min() - energy) / 2)
        weights = np.maximum(self.weights * likelihood, PROBABILITY_FLOOR)
        self.weights = weights / weights.sum()


class Profile:
    def __init__(self, item: Detection):
        """@brief 初始化可见宽高和曲面类别证据，不读取真值几何。
        @param item 当前实测点簇，世界系米。
        """
        self.width_m = 0.
        self.height_m = 0.
        self.sphere = 0
        self.cylinder = 0
        self.observe(item)

    def observe(self, item: Detection):
        """@brief 在成功关联后累积可见尺寸下界和曲面计数。
        @param item 本帧原始回波及曲面拟合状态，米。
        """
        if len(item.points_m) < MIN_FIT:
            return
        spans = np.ptp(item.points_m, axis=0)
        self.width_m = max(self.width_m, max(spans[PLANAR]))
        self.height_m = max(self.height_m, spans[Z])
        self.sphere += int(item.sphere)
        self.cylinder += int(item.fitted and not item.sphere)

    def difference(self, item: Detection, cfg: Settings) -> float:
        """@brief 使用可见尺度增量和可靠曲面冲突评价候选身份。
        @param item 候选实测，世界系米。
        @param cfg 观测门限参数。
        @return 非负米制惩罚，稀疏不可辨别时不附加惩罚。
        """
        if len(item.points_m) < MIN_FIT or not self.width_m:
            return 0.
        spans = np.ptp(item.points_m, axis=0)
        excess = max(0., max(spans[PLANAR]) - self.width_m) + max(0., spans[Z] - self.height_m)
        conflict = (item.sphere and self.cylinder > self.sphere
                    or item.fitted and not item.sphere and self.sphere > self.cylinder)
        return GEOMETRY_WEIGHT * excess + cfg.max_width_m * float(conflict)


class MemoryFilter(Filter):
    def __init__(self, item: Detection, stamp_ns: int, cfg: Settings, imm: bool):
        """@brief 将几何描述和可选运动分布绑定到单一身份生命周期。
        @param item 首帧实测点簇，世界系米。
        @param stamp_ns 实测纳秒。
        @param cfg 已验证的物理参数。
        @param imm 是否启用交互多模型。
        """
        super().__init__(item, stamp_ns, cfg)
        self.item = item
        self.gap_s = 0.
        self.profile = Profile(item)
        self.bank = Interaction(self) if imm else None

    def correct(self, item: Detection, stamp_ns: int):
        """@brief 只在完成整帧互斥分配后提交身份记忆，保持输出中心与原跟踪器同一契约。
        @param item 匹配到当前身份的实测，世界系米。
        @param stamp_ns 当前实测纳秒，严格递增。
        """
        self.gap_s = (stamp_ns - self.stamp_ns) / NS_PER_S
        self.item = item
        if self.bank is not None:
            self.bank.update((stamp_ns - self.stamp_ns) / NS_PER_S, item, self.cfg)
        self.profile.observe(item)
        super().correct(item, stamp_ns)

    def evidence(self, origin_m: np.ndarray, recovered: bool) -> Evidence:
        """@brief 在实测更新后快照该身份的动态质量，不持有点云跨线程引用。
        @param origin_m 当前雷达光心，世界系米。
        @param recovered 实测前是否存在遮挡证据且跨过正常采样间隔。
        @return 同一 ID 的几何、概率和滤波协方差对角线，缺失 IMM 则拒绝构造。
        """
        if self.bank is None:
            raise ValueError("Quality inference requires IMM")
        item = self.item
        variance = np.diag(self.cov).copy()
        return Evidence(len(item.points_m), item.strong, item.patch_score, item.sparse_score,
                        self.bank.weights[CV], self.bank.weights[BRAKE], self.gap_s, recovered,
                        item.fitted, item.sphere, self.state[VELOCITY].copy(),
                        self.bank.weights @ self.bank.states[:, VELOCITY], variance[POSITION], variance[VELOCITY],
                        item.center_m - self.state[POSITION], np.ptp(item.points_m, axis=0),
                        item.center_m - origin_m)
