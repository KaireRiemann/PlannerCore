"""在独立 Noetic 进程中重开 MARSIM 实验副本，检查空观测、完全滑出与回访。"""
import argparse
from collections import Counter
import json
import os
from pathlib import Path
from queue import Queue
import socket
import sqlite3
import subprocess
import time

import rosbag
import rospy
from livox_ros_driver2.msg import BeamFrame, RawBeam
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs.point_cloud2 import create_cloud_xyz32

from beam_audit import DORMANT, RESOLVED, TOPICS, points
from run_beam_demo import process

WAIT_S = 12
PERIOD_NS = 100_000_000
DISPLACEMENT_M = 40.0
NADIR_CDEG = 18_000


def records(message):
    """@brief 提取原方向面身份与持久指标，忽略仅本帧有效的遮挡、增益和已解决事件。
    @param message 世界系有向面 PointCloud2。
    @return 逐面视点数、多视点覆盖比例、休眠位。
    """
    cloud = points(message)
    result = {}
    for face in cloud:
        if face["status"] == RESOLVED:
            continue
        identity = tuple(face[name] for name in ("x", "y", "z", "direction"))
        if identity in result:
            raise ValueError("duplicate face")
        result[identity] = dict(views=int(face["views"]), coverage=float(face["coverage"]),
                                dormant=bool(face["status"] == DORMANT))
    return result


def tables(path):
    """@brief 读取无写者的二维对照表，保持确定的世界块顺序。
    @param path SQLite 历史库文件。
    @return 几何块和观测块原始内容。
    """
    with sqlite3.connect(path.as_uri() + "?mode=ro", uri=True) as connection:
        return {
            "geometry": connection.execute("SELECT * FROM blocks ORDER BY x,y,z").fetchall(),
            "views": connection.execute("SELECT data FROM frontier_views ORDER BY x,y,z").fetchall(),
        }


def exercise(odom, expected):
    """@brief 发送同戳空点云和向下的无测距样本，不给已有休眠面新增视点。
    @param[in,out] odom 实验末帧的世界位姿，仅本函数修改。
    @param expected 退出前的逐面指标。
    @return 分阶段逐面比较的结果，任一项不符抛异常。
    """
    rospy.init_node("frontier_reopen", anonymous=True, disable_signals=True)
    messages = Queue()
    output = rospy.Subscriber(TOPICS["faces"], PointCloud2, messages.put, queue_size=4)
    cloud = rospy.Publisher(TOPICS["cloud"], PointCloud2, queue_size=4)
    pose = rospy.Publisher(TOPICS["odom"], Odometry, queue_size=4)
    raw = rospy.Publisher(TOPICS["beams"], BeamFrame, queue_size=4)
    deadline = time.monotonic() + WAIT_S
    while not all(channel.get_num_connections() for channel in [output, cloud, pose, raw]):
        if time.monotonic() > deadline:
            raise TimeoutError("mapping subscriptions")
        time.sleep(0.05)

    # 首帧建立配对基准，再原位检查、跳出整个地图窗口、原路返回。
    start_x_m = odom.pose.pose.position.x
    stamp_ns = odom.header.stamp.to_nsec()
    stages = [("reference", 0), ("restart", 0), ("outside", DISPLACEMENT_M), ("revisit", 0)]
    report = {}
    for step, (stage, offset_m) in enumerate(stages, 1):
        seconds, nanos = divmod(stamp_ns + step * PERIOD_NS, 1_000_000_000)
        odom.header.stamp = rospy.Time(seconds, nanos)
        odom.pose.pose.position.x = start_x_m + offset_m
        batch = BeamFrame(sequence=step, packet_count=1, clock_synced=True)
        batch.header.stamp = odom.header.stamp
        batch.header.frame_id = "forest_body"
        batch.beams = [RawBeam(theta_cdeg=NADIR_CDEG)]
        pose.publish(odom)
        cloud.publish(create_cloud_xyz32(odom.header, []))
        raw.publish(batch)
        if stage == "reference":
            time.sleep(0.15)
            continue
        received = messages.get(timeout=WAIT_S)
        if received.header.stamp != odom.header.stamp:
            raise ValueError("out of order assessment")
        actual = records(received)
        target = expected if not offset_m else {}
        if actual != target:
            raise ValueError(f"{stage} mismatch across {len(actual)} faces")
        report[stage] = {"faces": len(actual), "dormant": sum(r["dormant"] for r in actual.values())}
    return report


def restart(folder, odom, expected):
    """@brief 仅对实验副本运行独立建图进程，不使用已在运行的 ROS master。
    @param folder 测试独占目录，含 map.sqlite 副本。
    @param[in,out] odom 仿真最后一次采样的里程计。
    @param expected 原始逐面证据统计。
    @return 重启与滑动的分阶段结果。
    """
    with socket.socket() as reserve:
        reserve.bind(("127.0.0.1", 0))
        _, port = reserve.getsockname()
    os.environ["ROS_MASTER_URI"] = f"http://127.0.0.1:{port}"
    os.environ["ROS_HOME"] = str(folder / "ros")
    launch = ["roslaunch", "-p", str(port), "boundary_mapping", "mapping.launch",
              "database:=" + str(folder / "map.sqlite"), "map_id:=forest_live",
              "range:=12.0", "blind:=0.2", "fine_grid:=true", "beam_observation:=true",
              "beam_frame:=forest_body", "lidar_translation:=[0.0,0.0,0.0]",
              "lidar_rotation:=[1.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,1.0]",
              "cloud:=" + TOPICS["cloud"], "odom:=" + TOPICS["odom"], "beams:=" + TOPICS["beams"]]
    with process(folder, "launch.log", launch) as child:
        deadline = time.monotonic() + WAIT_S
        while subprocess.run(["rosparam", "get", "/rosversion"], stdout=subprocess.DEVNULL,
                             stderr=subprocess.DEVNULL).returncode:
            if time.monotonic() > deadline or child.poll() is not None:
                raise TimeoutError("private master startup")
            time.sleep(0.05)
        try:
            return exercise(odom, expected)
        finally:
            rospy.signal_shutdown("reopen complete")


def main():
    """@brief 用在线输出核对历史复原，额外核对所有持久块字节并输出存储统计。"""
    parser = argparse.ArgumentParser()
    parser.add_argument("run", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    source = args.run.resolve()
    folder = args.output.resolve()
    folder.mkdir(parents=True, exist_ok=False)
    original = source / "map.sqlite"
    replica = folder / "map.sqlite"
    with sqlite3.connect(original.as_uri() + "?mode=ro", uri=True) as database:
        with sqlite3.connect(str(replica)) as copy:
            database.backup(copy)

    # 以采样戳选择末帧，避免 rosbag 异步到达顺序对验证的影响。
    latest = {}
    with rosbag.Bag(str(source / "scans.bag")) as bag:
        for topic, message, _ in bag.read_messages(topics=[TOPICS["faces"], TOPICS["odom"]]):
            if topic not in latest or message.header.stamp > latest[topic].header.stamp:
                latest[topic] = message
    odom = latest[TOPICS["odom"]]
    faces = latest[TOPICS["faces"]]
    if odom.header.stamp != faces.header.stamp:
        raise ValueError("missing final assessment")
    expected = records(faces)
    if not any(item["dormant"] for item in expected.values()):
        raise ValueError("no sleeping faces to verify")

    report = restart(folder, odom, expected)
    before = tables(original)
    if tables(replica) != before:
        raise ValueError("changed persistent rows")
    baseline = source / "report/reference/history.sqlite"
    report["storage"] = dict(view_blocks=len(before["views"]),
                             payload_bytes=sum(len(payload) for payload, in before["views"]),
                             with_views_bytes=original.stat().st_size,
                             without_views_bytes=baseline.stat().st_size)
    report["qualified_views_per_face"] = dict(Counter(r["views"] for r in expected.values()))
    result = json.dumps(report, indent=2, sort_keys=True)
    (folder / "summary.json").write_text(result + "\n")
    print(result)


if __name__ == "__main__":
    main()
