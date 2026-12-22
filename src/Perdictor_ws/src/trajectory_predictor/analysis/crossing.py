"""仅评估已分离的三维中心关联，切换 PYTHONPATH 可复测旧版本。"""
import json

import numpy as np

from perdictor.core.model import SENSOR_STEP_S, XYZ
from perdictor.core.tracking import Associator, NS_PER_S, Tracking

TRIALS = 200
SEED = 1729
SIDE_FRAMES = 6
SPEED_RANGE_M_S = (1., 3.)
LANE_RANGE_M = (0., 0.5)
CENTER_STD_M = 0.05
STEP_NS = round(SENSOR_STEP_S * NS_PER_S)
# 再次测量的间隔不超过两版共同允许的 0.4 秒。
GAPS = range(4)


def trial(generator: np.random.Generator, gap: int) -> int:
    """@brief 为反向匀速的两个目标随机设置速度和横向距离，交会时同时遮挡。
    @param[in,out] generator 可重放的随机流。
    @param gap 缺测帧数，0 到 3，中心始终分离提供。
    @return 两目标相邻可见时刻的 ID 变化次数，包括失联后重现。
    """
    tracker = Associator(Tracking())
    lane_m = generator.uniform(*LANE_RANGE_M)
    speeds_m_s = generator.uniform(*SPEED_RANGE_M_S, size=2)
    forward, backward = speeds_m_s
    previous = None
    switches = 0
    # 遮挡区关于两目标纵向位置重合的时刻对称。真值只用来为输入行标注身份。
    for frame in range(2 * SIDE_FRAMES + gap):
        stamp_ns = (frame + 1) * STEP_NS
        if SIDE_FRAMES <= frame < SIDE_FRAMES + gap:
            tracker.assign(stamp_ns, np.empty((0, XYZ)))
            continue
        time_s = (frame - SIDE_FRAMES - (gap - 1) / 2) * SENSOR_STEP_S
        centers = np.array([[forward * time_s, 0., 0.], [-backward * time_s, lane_m, 0.]])
        centers += generator.normal(scale=CENTER_STD_M, size=centers.shape)

        # 输入顺序随机，按返回的精确中心关联到已知行号，不根据真值调整分配。
        assigned = tracker.assign(stamp_ns, generator.permutation(centers))
        index = {point.tobytes(): key for key, point in assigned.items()}
        ids = np.array([index[point.tobytes()] for point in centers])
        if previous is not None:
            switches += np.count_nonzero(previous != ids)
        previous = ids
    return int(switches)


def main():
    """@brief 各遮挡长度复用相同样本序列，输出独立试验的全部切换次数。"""
    results = {}
    for gap in GAPS:
        generator = np.random.default_rng(SEED)
        results[gap] = [trial(generator, gap) for _ in range(TRIALS)]
    print(json.dumps(results))


if __name__ == "__main__":
    main()
