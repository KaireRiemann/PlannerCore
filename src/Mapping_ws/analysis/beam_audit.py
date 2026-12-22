"""对照无旁路的独立稠密回放，审计 MARSIM 方向、休眠、唤醒与测试板。"""
import argparse
import csv
import sqlite3
import subprocess
from pathlib import Path

import numpy as np
import rosbag

FIRST_EMPTY = 11
THIRD_VIEW = 51
REVEAL = 71
LAST = 80
ACTIVE, CHANGE_VIEW, DORMANT, RESOLVED, OUTSIDE = range(5)
TOPICS = {
    "odom": "/forest_sim/odom",
    "cloud": "/forest_sim/cloud",
    "beams": "/forest_sim/beams",
    "occupied": "/boundary_mapping/occupied",
    "fine": "/boundary_mapping/fine_occupied",
    "clear": "/boundary_mapping/observed_clear",
    "faces": "/boundary_mapping/frontier_assessment",
}


def points(message):
    """@brief 按字段名和真实跨距解码本实验的小端单行浮点云。
    @param message 录包中的 ROS PointCloud2。
    @return 只读结构化视图，非实验布局拒绝。
    """
    if message.is_bigendian or message.height != 1:
        raise ValueError("unsupported cloud")
    layout = np.dtype({
        "names": [field.name for field in message.fields],
        "formats": ["<f4"] * len(message.fields),
        "offsets": [field.offset for field in message.fields],
        "itemsize": message.point_step,
    })
    return np.frombuffer(message.data, dtype=layout)


def panel(cloud):
    """@brief 仅取 -X 测试板内的栅格中心，排除初始化地板。
    @param cloud 世界系结构化点数组（米）。
    @return 去重的世界格中心集合。
    """
    selected = cloud[(cloud["x"] >= -2) & (cloud["x"] < -1.75)
                     & (cloud["z"] >= 1) & (cloud["z"] < 2) & (abs(cloud["y"]) < 0.75)]
    return set(zip(selected["x"], selected["y"], selected["z"]))


def blocks(path):
    """@brief 只读打开已关闭写入的历史库。
    @param path 数据库路径。
    @return 所有压缩块和六向前沿面数，按世界坐标排序。
    """
    with sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True) as database:
        return database.execute("SELECT * FROM blocks ORDER BY x,y,z").fetchall()


def collect(path):
    """@brief 按扫描时间戳关联异步输出，拒绝缺帧。原始方向只计数。
    @param path 实验录包路径。
    @return 时间戳到具名话题的字典，所有消息保留对应原始时刻。
    """
    by_topic = {topic: key for key, topic in TOPICS.items()}
    scans = {}
    with rosbag.Bag(str(path)) as bag:
        for topic, message, _ in bag.read_messages(topics=list(by_topic)):
            key = by_topic[topic]
            row = scans.setdefault(message.header.stamp.to_nsec(), {})
            if key in row:
                raise ValueError("duplicate " + key)
            if key == "beams":
                row[key] = sum(beam.depth_mm == 0 for beam in message.beams)
            elif key == "odom":
                row[key] = message.pose.pose.position.y
            else:
                row[key] = points(message)
    if len(scans) != LAST:
        raise ValueError("expected 80 complete frames")
    return scans


def summarize(scans, output):
    """@brief 审计分离的实际有向面，不能用两帧面数之差替代身份匹配。
    @param scans 逐帧观测、地图与任务输出。
    @param output 结果目录，仅在成功时写入审计表。
    @return 各帧统计和旧休眠面获得正收益的数量。
    """
    rows = []
    sleeping = set()
    improved = set()
    snapshot_rows = []
    for number, stamp in enumerate(sorted(scans), start=1):
        scan = scans[stamp]
        if number == 1:
            continue
        faces = scan["faces"]
        status = faces["status"].astype(int)
        counts = np.bincount(status, minlength=OUTSIDE + 1)
        coarse = panel(scan["occupied"])
        fine = panel(scan["fine"])

        # 先建立的板必须始终存在。失效期全场没有有效测距，也不得产生清除票。
        if number == FIRST_EMPTY - 1:
            reference = (coarse, fine)
            if not coarse or not fine:
                raise ValueError("panel not present")
        if number >= FIRST_EMPTY and (coarse, fine) != reference:
            raise ValueError("panel changed at frame " + str(number))
        if FIRST_EMPTY <= number < REVEAL:
            if len(scan["cloud"]) or len(scan["clear"]) or not scan["beams"]:
                raise ValueError("unexpected XYZ, clear or missing beams")
            if np.any(faces["gain"]):
                raise ValueError("false information gain")
        if number < THIRD_VIEW and counts[DORMANT]:
            raise ValueError("slept without three viewpoints")

        # 记录正面同一位置、法向的重新确认，忽略仅由新增面引起的总数变化。
        if number >= REVEAL - 1:
            for face in faces:
                identity = tuple(face[key] for key in ("x", "y", "z", "direction"))
                if number == REVEAL - 1 and face["status"] == DORMANT:
                    sleeping.add(identity)
                if identity in sleeping and face["gain"] > 0 and face["status"] != DORMANT:
                    improved.add(identity)
                if number in (REVEAL - 1, REVEAL):
                    snapshot_rows.append((number, *identity, int(face["status"]), float(face["gain"])))
        rows.append(dict(frame=number, y_m=scan["odom"], no_return=scan["beams"],
                         valid=len(scan["cloud"]), clear=len(scan["clear"]),
                         panel_coarse=len(coarse), panel_fine=len(fine),
                         active=counts[ACTIVE], change_view=counts[CHANGE_VIEW],
                         dormant=counts[DORMANT], resolved=counts[RESOLVED],
                         positive_gain=int(np.count_nonzero(faces["gain"])),
                         recovered=len(improved)))
    if not sleeping or not improved:
        raise ValueError("no dormant or recovered faces")
    with (output / "faces.csv").open("w", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(("frame", "x", "y", "z", "direction", "status", "gain"))
        writer.writerows(snapshot_rows)
    return rows, len(improved)


def main():
    """@brief 用 Noetic 回放同一 XYZ 输入，逐格检查概率、观测与历史库。"""
    parser = argparse.ArgumentParser()
    parser.add_argument("run", type=Path, help="包含 scans.bag、map.sqlite 的实验目录")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    bag = args.run / "scans.bag"
    replay = args.output / "reference"
    subprocess.run(["rosrun", "boundary_mapping", "mapping_replay", str(bag), str(replay),
                    TOPICS["cloud"], TOPICS["odom"], "0", "0", "0", "1.125",
                    "--beam-demo", "--hierarchical", "--ray-updates=block"], check=True)
    reference = blocks(replay / "history.sqlite")
    if blocks(args.run / "map.sqlite") != reference:
        raise ValueError("compressed history mismatch")
    rows, recovered = summarize(collect(bag), args.output)
    with (args.output / "frames.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys(), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    print("PASS", len(reference), "identical blocks,", recovered, "dormant faces with new evidence")


if __name__ == "__main__":
    main()
