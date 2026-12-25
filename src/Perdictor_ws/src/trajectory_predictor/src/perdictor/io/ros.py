"""ROS1 边界只处理消息格式，不在模型中引入 ROS。"""
from dataclasses import fields
from typing import Dict

import numpy as np
import rospy
from geometry_msgs.msg import Point, Vector3
from sensor_msgs.msg import PointField
from trajectory_predictor.msg import Coast, PredictionArray, Prediction, ObservationQuality, Target, TargetArray

from perdictor.core.evidence import Evidence
from perdictor.core.model import SENSOR_STEP_S, XYZ
from perdictor.core.tracking import NS_PER_S, Positions
from perdictor.runtime.stream import CoastEstimate, Trajectory


def decode_cloud(cloud) -> np.ndarray:
    """@brief 读取 Mapping 发布的小端 float32 XYZ 格心，兼容行尾填充。
    @param cloud 本次回调借用的世界系 PointCloud2。
    @return 独立三维格心数组（米），布局或数值错误抛出 ValueError。
    """
    fields = {field.name: field for field in cloud.fields}
    if cloud.is_bigendian or cloud.row_step < cloud.width * cloud.point_step:
        raise ValueError("Unsupported cloud layout")
    if len(cloud.data) < cloud.height * cloud.row_step:
        raise ValueError("Truncated point cloud")
    if not cloud.width or not cloud.height:
        return np.empty((0, XYZ))

    # 按实际字段偏移读取，不能假设 PointCloud2 中没有对齐字节。
    columns = []
    scalar = np.dtype("<f4")
    for name in "xyz":
        field = fields.get(name)
        if field is None or field.count != 1 or field.datatype != PointField.FLOAT32:
            raise ValueError("Expected float32 XYZ")
        if field.offset + scalar.itemsize > cloud.point_step:
            raise ValueError("Invalid point layout")
        values = np.ndarray((cloud.height, cloud.width), dtype=scalar, buffer=cloud.data,
                            offset=field.offset, strides=(cloud.row_step, cloud.point_step))
        columns.append(values.reshape(-1))
    points = np.column_stack(columns).astype(np.float64)
    if not np.isfinite(points).all():
        raise ValueError("Nonfinite grid point")
    return points


def decode_targets(message) -> Positions:
    """@brief 从外部跟踪器复制可见目标中心。
    @param message 借用同一世界系、同一时刻的 TargetArray。
    @return 编号到中心位置（米）的映射，重复编号直接拒绝。
    """
    positions = {}
    for target in message.targets:
        if target.id in positions:
            raise ValueError("Duplicate target id")
        point = target.center
        positions[target.id] = np.array([point.x, point.y, point.z])
    return positions


def quality_message(key: int, data: Evidence) -> ObservationQuality:
    """@brief 将实测状态快照编码为带显式编号的 ROS 消息。
    @param key 当前轨迹编号。
    @param data 同一世界系的观测质量快照。
    @return 独立消息，非法快照拒绝发送。
    """
    if not data.isValid():
        raise ValueError("Invalid measurement metadata")
    result = ObservationQuality(id=key)
    for field in fields(data):
        value = getattr(data, field.name)
        setattr(result, field.name, Vector3(*value) if field.type is np.ndarray else value)
    return result


def decode_quality(message: TargetArray) -> dict:
    """@brief 将 ROS 各具名质量字段按身份解码，拒绝重复或损坏的记录。
    @param message 本帧的目标数组，借用至函数返回。
    @return 每个身份的独立快照，缺失或多余的身份由时间窗校验。
    """
    result = {}
    for observation in message.quality:
        if observation.id in result:
            raise ValueError("Duplicate quality id")
        values = {}
        for field in fields(Evidence):
            item = getattr(observation, field.name)
            values[field.name] = np.array([item.x, item.y, item.z]) if field.type is np.ndarray else item
        data = Evidence(**values)
        if not data.isValid():
            raise ValueError("Invalid quality message")
        result[observation.id] = data
    return result


def accepted(message: TargetArray, positions: Positions, forecasts: dict) -> TargetArray:
    """@brief 在同一采样时刻输出已通过质量筛选的实测子集，不附加缺测估计。
    @param message 输入实测与质量，回调期间只读。
    @param positions 同一时刻经可选校正的候选中心，世界系米。
    @param forecasts 已发布预测映射。
    @return 共享原只读消息成员的筛后数组。
    """
    targets = [Target(id=key, center=Point(*positions[key])) for key in forecasts]
    return TargetArray(header=message.header, targets=targets,
                       quality=[item for item in message.quality if item.id in forecasts])


def output(header, positions: Positions, forecasts: Dict[int, Trajectory],
           coasts: Dict[int, CoastEstimate]) -> PredictionArray:
    """@brief 沿用输入采样时刻和世界参考系封装预测，未关联目标不生成虚假中心。
    @param header 只读输入消息头。
    @param positions 输入目标中心（米）。
    @param forecasts 已验证的未来轨迹，第一点位于一步之后。
    @param coasts 当前帧缺测且尚未过期的外推中心（米），与可见编号互斥。
    @return 由调用方持有的批次消息，空批次不代表空间已清空。
    """
    response = PredictionArray(header=header, step=rospy.Duration.from_sec(SENSOR_STEP_S))
    for target_id, item in forecasts.items():
        message = Prediction(id=target_id, observed=Point(*positions[target_id]),
                             method=item.method, observations=item.observations)
        message.future = [Point(*coords) for coords in item.future_m]
        if item.radius90_m is not None:
            message.radius90_m = item.radius90_m.tolist()
        response.predictions.append(message)
    response.rejected_ids = sorted(positions.keys() - forecasts.keys())
    for target_id, estimate in coasts.items():
        last = rospy.Time(*divmod(estimate.observed_ns, NS_PER_S))
        response.coasts.append(Coast(id=target_id, last_observation=last, estimated=Point(*estimate.estimated_m)))
    return response
