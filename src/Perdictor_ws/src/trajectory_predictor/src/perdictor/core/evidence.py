"""观测质量契约和因果时序编码。所有向量使用同一世界坐标轴。"""
from collections import deque
from dataclasses import dataclass, fields

import numpy as np

from perdictor.core.model import HISTORY, XYZ
from perdictor.core.tracking import NS_PER_S


@dataclass(frozen=True)
class Evidence:
    points: int
    strong: int
    patch_score: float
    sparse_score: float
    cv_probability: float
    brake_probability: float
    gap_s: float
    recovered: bool
    fitted: bool
    sphere: bool
    velocity_m_s: np.ndarray
    imm_velocity_m_s: np.ndarray
    position_var_m2: np.ndarray
    velocity_var_m2_s2: np.ndarray
    offset_m: np.ndarray
    extent_m: np.ndarray
    ray_m: np.ndarray

    def isValid(self) -> bool:
        """@brief 检查实测点数、分类和运动概率、对角方差与恢复时间。
        @return 有限、单位一致且模型概率归一时为真。
        """
        scores = (self.patch_score, self.sparse_score, self.cv_probability, self.brake_probability)
        if not all(0 <= value <= 1 for value in scores) or not np.isclose(self.cv_probability + self.brake_probability, 1.):
            return False
        if not (self.points > 0 and 0 <= self.strong <= self.points and np.isfinite(self.gap_s) and self.gap_s >= 0):
            return False
        for field in fields(self):
            if field.type is np.ndarray:
                value = getattr(self, field.name)
                if value.shape != (XYZ,) or not np.isfinite(value).all():
                    return False
        return (self.position_var_m2 > 0).all() and (self.velocity_var_m2_s2 > 0).all() and (self.extent_m >= 0).all()

    def encode(self) -> np.ndarray:
        """@brief 将可解释标量和三维向量归一化，方差转换为标准差。
        @return 按下方具名特征布局排列的单次实测，不含绝对位置和身份编号。
        """
        if not self.isValid():
            raise ValueError("Invalid observation quality")
        scalars = [np.log1p(self.points), self.strong / self.points, self.patch_score, self.sparse_score,
                   self.cv_probability, self.brake_probability, self.gap_s, self.recovered, self.fitted, self.sphere]
        return np.concatenate((scalars, self.velocity_m_s, self.imm_velocity_m_s,
                               np.sqrt(self.position_var_m2), np.sqrt(self.velocity_var_m2_s2),
                               self.offset_m, self.extent_m, self.ray_m / max(np.linalg.norm(self.ray_m), 1.)))


LOG_COUNT, SHARE, PATCH, SPARSE, CRUISE, BRAKING, GAP, RESTORED, FITTED, SPHERE = range(10)
VELOCITY = slice(SPHERE + 1, SPHERE + 1 + XYZ)
IMM_SPEED = slice(VELOCITY.stop, VELOCITY.stop + XYZ)
POSITION_STD = slice(IMM_SPEED.stop, IMM_SPEED.stop + XYZ)
VELOCITY_STD = slice(POSITION_STD.stop, POSITION_STD.stop + XYZ)
OFFSET = slice(VELOCITY_STD.stop, VELOCITY_STD.stop + XYZ)
EXTENT = slice(OFFSET.stop, OFFSET.stop + XYZ)
RAY = slice(EXTENT.stop, EXTENT.stop + XYZ)
POSITION = slice(RAY.stop, RAY.stop + XYZ)
TIME = POSITION.stop
SEEN = TIME + 1
WIDTH = SEEN + 1


class QualityWindow:
    def __init__(self, max_gap_s: float):
        """@brief 创建单写者时间窗，不依据预测结果决定实测历史。
        @param max_gap_s 允许继承历史的最大观测间隔，秒。
        """
        if not np.isfinite(max_gap_s) or max_gap_s <= 0:
            raise ValueError("Invalid history lifetime")
        self.max_gap_s = max_gap_s
        self.frames = deque(maxlen=HISTORY)

    def push(self, stamp_ns: int, positions: dict, evidence: dict) -> np.ndarray:
        """@brief 使用当前及过去的实测构造批次，保留缺测槽，长遮挡后从头积累。
        @param stamp_ns 严格递增的传感器采样纳秒。
        @param positions 当前世界系中心字典，米。
        @param evidence 同一批 ID 的观测质量，按 ID 对齐。
        @return 与 positions 顺序相同的批量特征，非法输入抛异常且不提交当前帧。
        """
        if stamp_ns <= 0 or (self.frames and stamp_ns <= self.frames[-1][0]) or positions.keys() != evidence.keys():
            raise ValueError("Unaligned quality frame")
        current = {}
        for key, center in positions.items():
            if center.shape != (XYZ,) or not np.isfinite(center).all():
                raise ValueError("Invalid measurement")
            current[key] = np.concatenate((evidence[key].encode(), center))
        self.frames.append((stamp_ns, current))

        # 位置只相对当帧中心，避免全局位置变成网络识别特定通道的依据。
        batch = np.zeros((len(current), HISTORY, WIDTH), dtype=np.float32)
        for row, key in enumerate(current):
            last_ns = stamp_ns
            for age, (prior_ns, records) in enumerate(reversed(self.frames)):
                if (last_ns - prior_ns) / NS_PER_S > self.max_gap_s:
                    break
                if key not in records:
                    continue
                slot = HISTORY - age - 1
                batch[row, slot, :TIME] = records[key]
                batch[row, slot, POSITION] = records[key][POSITION] - positions[key]
                batch[row, slot, TIME] = (prior_ns - stamp_ns) / NS_PER_S
                batch[row, slot, SEEN] = 1
                last_ns = prior_ns
        return batch
