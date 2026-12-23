# header.stamp 为报告时刻，地图时间见 map_stamp。仅用于静态几何诊断。
std_msgs/Header header
string phase
uint64 generation
string map_id
uint64 map_revision
time map_stamp
bool has_goal
