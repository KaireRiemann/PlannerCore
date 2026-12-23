"""额外的静态森林移动传感器负对照，使用 CPU 以直接读取标准 ROS 录包。"""
from dataclasses import replace
import json
from pathlib import Path

import numpy as np
import rosbag

from perdictor.frontend.detector import Detector, ViewChanged
from perdictor.frontend.types import Settings
from perdictor.io.ros import decode_cloud

ROOT = Path(__file__).resolve().parents[1]
BAG = ROOT / "../../../Mapping_ws/runs/forest/lidar3/forest.bag"


def check(cfg: Settings) -> dict:
    """@brief 逐帧区分视点拒绝、参考预热和实际误报。
    @param cfg 标定和视点门限。
    @return 每帧状态与接受帧中误报总数，不将拒绝帧记作真阴性。
    """
    detector = Detector(cfg, "cpu")
    rows = []
    with rosbag.Bag(str(BAG)) as source:
        poses = {msg.header.stamp: msg.pose.pose.position for _, msg, _ in source.read_messages(topics=["/Odometry"])}
        for _, cloud, _ in source.read_messages(topics=["/cloud_registered"]):
            point = poses[cloud.header.stamp]
            sensor_m = np.array([point.x, point.y, point.z])
            was_calibrating = detector.surface.count < cfg.background_frames
            try:
                targets = detector.update(cloud.header.stamp.to_nsec(), decode_cloud(cloud), sensor_m)
            except ViewChanged:
                rows.append(dict(status="rejected"))
                continue
            status = "calibrating" if was_calibrating or detector.surface.count < cfg.background_frames else "accepted"
            rows.append(dict(status=status, candidates=len(targets)))
    return dict(rows=rows, rejected=sum(row["status"] == "rejected" for row in rows),
                candidates=sum(row["candidates"] for row in rows if "candidates" in row))


if __name__ == "__main__":
    config = Settings()
    result = dict(fixed=check(config), unrestricted=check(replace(config, max_origin_shift_m=config.extent_m)))
    (ROOT / "results/cloud/viewpoint.json").write_text(json.dumps(result, indent=2) + "\n")
