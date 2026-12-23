// 仅读取场景生成传感器观测。下游地图不接收 PCD 真值。
#include <marsim_render/marsim_render.hpp>
#include <rosbag/bag.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <filesystem>
#include <fstream>
#include <chrono>
#include <cstring>

int main(int argc,char** argv) try {
    if (argc!=3 || (std::string(argv[1])!="2" && std::string(argv[1])!="3"))
        throw std::invalid_argument("usage: marsim_forest 2|3 NEW_OUTPUT_DIR");
    ros::Time::init();
    namespace fs=std::filesystem;
    fs::path out(argv[2]);
    if (!fs::create_directories(out)) throw std::runtime_error("use a new output directory");
    std::ifstream file(std::string(SCENE_DIR)+"forest_route.txt");
    std::vector<Eigen::Vector3f> route;
    float x,y,z;
    while (file>>x>>y>>z) route.emplace_back(x,y,z);
    if (route.size()!=25) throw std::runtime_error("expected 25 forest poses");
    marsim::MarsimRender sensor(std::string(SCENE_DIR)+"forest_"+argv[1]+".yaml");
    if (!glfwGetCurrentContext() || !glGetString(GL_RENDERER))
        throw std::runtime_error("cannot create OpenGL context, use xvfb-run");
    std::ofstream(out/"renderer.txt")<<glGetString(GL_RENDERER)<<'\n';
    std::ofstream log(out/"scans.csv");
    log.exceptions(std::ios::failbit|std::ios::badbit);
    log<<"frame,route_index,points,cloud_hash,render_ms\n";
    rosbag::Bag bag((out/"forest.bag").string(),rosbag::bagmode::Write);
    for (int frame=0;frame<61;++frame) {
        int k=frame<10 ? 0 : frame<34 ? frame-9 : frame<58 ? 57-frame : 0;
        auto pose=route.at(k);
        pcl::PointCloud<pcl::PointXYZI>::Ptr points(new pcl::PointCloud<pcl::PointXYZI>);
        auto t0=std::chrono::steady_clock::now();
        sensor.renderOnceInWorld(pose,Eigen::Quaternionf::Identity(),frame*.1,points);
        double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();
        if (points->empty()) throw std::runtime_error("empty scan");
        nav_msgs::Odometry od;
        od.header.frame_id="world";
        od.header.stamp=ros::Time(1+frame/10,(frame%10)*100000000);
        od.header.seq=frame;
        od.child_frame_id="body";
        auto& p=od.pose.pose;
        p.position.x=pose.x(); p.position.y=pose.y(); p.position.z=pose.z();
        p.orientation.w=1;
        sensor_msgs::PointCloud2 scan;
        scan.header=od.header;
        scan.height=1;
        sensor_msgs::PointCloud2Modifier mod(scan);
        mod.setPointCloud2FieldsByString(1,"xyz");
        mod.resize(points->size());
        sensor_msgs::PointCloud2Iterator<float> it(scan,"x");
        uint64_t hash=14695981039346656037ULL;
        for (auto& point:*points) {
            for (int a=0;a<3;++a) {
                float v=point.data[a];
                if (!std::isfinite(v)) throw std::runtime_error("nonfinite return");
                uint32_t bits;
                std::memcpy(&bits,&v,sizeof(bits));
                hash=(hash ^ bits)*1099511628211ULL;
                it[a]=v;
            }
            ++it;
        }
        bag.write("/Odometry",od.header.stamp,od);
        bag.write("/cloud_registered",scan.header.stamp,scan);
        log<<frame<<','<<k<<','<<points->size()<<','<<hash<<','<<ms<<'\n';
    }
    bag.close();
    log.close();
    std::cout<<"MARSIM: 61 frames written to "<<out<<"\n";
} catch (const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
