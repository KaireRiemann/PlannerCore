# 第 k 个点（k 从 1 开始）的时刻为 header.stamp + k * step。
std_msgs/Header header
duration step
Prediction[] predictions
# 缺测轨迹与当前观测互斥，禁止作为新观测回灌。
Coast[] coasts
