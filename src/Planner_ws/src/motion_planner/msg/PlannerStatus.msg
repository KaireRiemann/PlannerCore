# header.stamp 为报告时刻，地图时间见 map_stamp。仅用于静态几何诊断。
std_msgs/Header header
string phase
uint64 generation
string map_id
uint64 map_revision
time map_stamp
bool has_goal
# 仅当前版本的样条预览填写下列诊断，不提供执行授权。
bool has_trajectory
uint32 pieces
float64 duration_s
uint32 iterations
uint32 evaluations
uint32 factorizations
