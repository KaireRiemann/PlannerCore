"""仅隔离仿真和测试使用的 ROS 连接屏障。"""
from xmlrpc.client import ServerProxy

import rospy


def tracker_linked() -> bool:
    """@brief 检查首帧发出前追踪器到预测器的内部 TCPROS 连接。
    @return 标准实验节点已连接返回真，节点未启动或正在连接返回假。
    """
    caller = rospy.get_name()
    status, _, uri = rospy.get_master().lookupNode("/cloud_tracker")
    if status != 1:
        return False

    # 只看首尾节点连接数无法保证中间的话题已完成握手。
    with ServerProxy(uri) as tracker:
        status, _, links = tracker.getBusInfo(caller)
    if status != 1:
        return False
    for _, destination, _, _, topic, connected, *_ in links:
        if destination == "/trajectory_predictor" and topic == "/cloud_tracker/targets":
            return bool(connected)
    return False
