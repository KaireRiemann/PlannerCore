uint64 id
geometry_msgs/Point observed
string method
uint32 observations
geometry_msgs/Point[] future
# 与 future 对齐的逐步三维中心误差 90% 半径，米。旧模型为空。
float32[] radius90_m
