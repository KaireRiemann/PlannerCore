"""将森林录包解码为逐帧 ASCII 元数据与小端 XYZ 浮点数据。"""
from pathlib import Path
import argparse

import numpy as np
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore


def export(bag: Path, output: Path) -> None:
    """@brief 导出原点重合、单位旋转、世界系坐标为米的同戳点云，格式不符即中止。
    @param bag MARSIM 森林 ROS1 录包。
    @param output 新建的数据文件，拒绝覆盖。
    """
    store = get_typestore(Stores.ROS1_NOETIC)
    poses = {}
    with Reader(bag) as reader, output.open("xb") as stream:
        # 固定森林录包的里程计先于同戳扫描到达，禁止用旧位置代替。
        for connection, stamp_ns, data in reader.messages():
            if connection.topic not in {"/Odometry", "/cloud_registered"}:
                continue
            message = store.deserialize_ros1(data, connection.msgtype)
            stamp = message.header.stamp
            if stamp.sec * 10**9 + stamp.nanosec != stamp_ns or message.header.frame_id != "world":
                raise ValueError("unexpected time or reference frame")
            if connection.topic == "/Odometry":
                poses[stamp_ns] = message.pose.pose.position
                continue

            # 只取原生世界系 XYZ，忽略强度并剔除无效回波。
            position = poses.pop(stamp_ns)
            fields = {field.name: field for field in message.fields}
            if message.is_bigendian or message.height != 1:
                raise ValueError("unexpected cloud layout")
            if any(fields[axis].datatype != fields[axis].FLOAT32 for axis in "xyz"):
                raise ValueError("expected float32")
            xyz = np.column_stack([
                np.ndarray(message.width, dtype="<f4", buffer=message.data,
                           offset=fields[axis].offset, strides=(message.point_step,))
                for axis in "xyz"
            ])
            xyz = xyz[np.isfinite(xyz).all(axis=1)]
            stream.write(f"{stamp_ns} {position.x} {position.y} {position.z} {len(xyz)}\n".encode())
            stream.write(xyz.tobytes())
        if poses:
            raise ValueError("unpaired odometry")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("bag", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    export(args.bag, args.output)
