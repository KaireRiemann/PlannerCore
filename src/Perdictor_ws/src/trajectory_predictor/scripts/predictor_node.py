#!/usr/bin/env python3
from pathlib import Path
from threading import Lock

import message_filters
import rospy
import torch
from sensor_msgs.msg import PointCloud2
from trajectory_predictor.msg import PredictionArray, TargetArray

from perdictor.core.model import SENSOR_STEP_S
from perdictor.core.tracking import Associator, Tracking
from perdictor.io.checkpoint import load_model, load_quality, load_center
from perdictor.io.ros import accepted, decode_cloud, decode_quality, decode_targets, output
from perdictor.runtime.stream import Stream
from perdictor.runtime.quality_stream import QualityStream

SYNC_DEPTH = 4
LOG_INTERVAL_S = 2.0


class Node:
    def __init__(self):
        """@brief 严格校验 ROS 私有参数；权重和设备不可用时明确拒绝启动。"""
        config = Tracking(**rospy.get_param("~tracking"))
        mode = rospy.get_param("~mode")
        device = rospy.get_param("~device")
        self.frame = rospy.get_param("~frame")
        if not config.isValid() or not self.frame or device not in ("cpu", "cuda"):
            raise ValueError("Invalid predictor settings")
        model = load_model(Path(rospy.get_param("~weights")), mode, SENSOR_STEP_S)
        forecast = rospy.get_param("~quality", False)
        screen = rospy.get_param("~screen", False)
        refine = rospy.get_param("~refine", False)
        if refine and not (forecast and screen):
            raise ValueError("Center refinement requires both quality and screening")
        self.use_quality = forecast or screen
        if self.use_quality:
            if rospy.get_param("~input") != "targets":
                raise ValueError("Quality requires target evidence")
            network = load_quality(Path(rospy.get_param("~quality_weights"))).to(device)
            center = load_center(Path(rospy.get_param("~center_weights"))).to(device) if refine else None
            self.stream = QualityStream(config, model.to(device), device, network, forecast, screen, center)
        else:
            self.stream = Stream(config, model.to(device), device)
        self.tracker = Associator(config)
        self.lock = Lock()

        # 只读旁路，不向静态概率、历史或飞控话题回写。
        self.publisher = rospy.Publisher("~predictions", PredictionArray, queue_size=1)
        source = rospy.get_param("~input")
        if source == "targets":
            self.accepted = rospy.Publisher("~accepted", TargetArray, queue_size=1)
            self.subscriber = rospy.Subscriber("~targets", TargetArray, self.consume, queue_size=1)
        elif source == "mapping":
            self.hits = message_filters.Subscriber("~hits", PointCloud2, queue_size=SYNC_DEPTH)
            self.clear = message_filters.Subscriber("~clear", PointCloud2, queue_size=SYNC_DEPTH)
            self.sync = message_filters.TimeSynchronizer([self.hits, self.clear], SYNC_DEPTH)
            self.sync.registerCallback(self.consume)
        else:
            raise ValueError("Expected mapping or targets input")
        rospy.loginfo("Predictor ready, input=%s mode=%s device=%s", source, mode, device)

    def consume(self, message, clear=None):
        """@brief 串行处理精确配对的采样；无效输入不发布，回放倒退须重启。
        @param message 借用目标消息或命中格心，时间为传感器帧末时刻。
        @param clear Mapping 模式下同帧的有效穿越点云，外部目标模式为空。
        """
        with self.lock:
            header = message.header
            stamp_ns = header.stamp.to_nsec()
            if stamp_ns <= 0 or header.frame_id != self.frame:
                rospy.logwarn_throttle(LOG_INTERVAL_S, "Invalid time or frame")
                return
            if self.stream.last_ns is not None and stamp_ns <= self.stream.last_ns:
                rospy.logwarn_throttle(LOG_INTERVAL_S, "Dropped out-of-order observations")
                return

            # 拒收损坏或跨参考系数据。TimeSynchronizer 的回调不能泄漏异常。
            try:
                if clear is None:
                    positions = decode_targets(message)
                else:
                    if clear.header.frame_id != self.frame or clear.header.stamp != header.stamp:
                        raise ValueError("Inconsistent observation pair")
                    positions = self.tracker.update(stamp_ns, decode_cloud(message), decode_cloud(clear))
                if self.use_quality:
                    forecasts = self.stream.update_quality(stamp_ns, positions, decode_quality(message))
                    positions = self.stream.positions
                else:
                    forecasts = self.stream.update(stamp_ns, positions)
                if clear is None:
                    self.accepted.publish(accepted(message, positions, forecasts))
                self.publisher.publish(output(header, positions, forecasts, self.stream.coasts))
            except (ValueError, RuntimeError, OverflowError) as error:
                rospy.logerr_throttle(LOG_INTERVAL_S, str(error))


if __name__ == "__main__":
    rospy.init_node("trajectory_predictor")
    torch.set_num_threads(1)
    node = Node()
    rospy.spin()
