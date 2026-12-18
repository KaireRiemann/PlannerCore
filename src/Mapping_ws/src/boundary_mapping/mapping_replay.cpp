#include "map_manager/cloud_callback.hpp"
#include "tests/forest_audit.hpp"
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>

using namespace mapping;
namespace fs=std::filesystem;
int main(int argc,char** argv) try {
    Config cfg;
    cfg.ray_updates=RayUpdates::Direct; // 保持 --hierarchical 作为原始基准
    bool forest=false;
    for (int i=9;i<argc;++i) {
        const std::string arg=argv[i];
        if (arg=="--forest") forest=true;
        else if (arg=="--fine" || arg=="--hierarchical") {
            cfg.fine_grid=true;
            cfg.hierarchical_raycast=arg=="--hierarchical";
        }
        else if (arg=="--no-observations") cfg.observation_frames=0;
        else if (arg.rfind("--ray-updates=",0)==0) cfg.ray_updates=parseRayUpdates(arg.substr(14));
        else throw std::invalid_argument("unknown option "+arg);
    }
    if (argc<9) {
        std::cerr<<"usage: mapping_replay bag NEW_OUT_DIR cloud_topic odom_topic tx ty tz slice_z_m [--forest] [--fine | --hierarchical] [--ray-updates=direct|block|saturated|sorted|simd] [--no-observations]\n";
        return 2;
    }
    if (cfg.ray_updates!=RayUpdates::Direct && (!cfg.fine_grid || !cfg.hierarchical_raycast))
        throw std::invalid_argument("--ray-updates requires --hierarchical");
    const Point offset{std::stod(argv[5]),std::stod(argv[6]),std::stod(argv[7])};
    ros::Time::init();
    rosbag::Bag bag(argv[1],rosbag::bagmode::Read);
    std::map<ros::Time,Odom::ConstPtr> poses;
    for (const auto& msg:rosbag::View(bag,rosbag::TopicQuery(argv[4]))) {
        auto o=msg.instantiate<Odom>();
        if (o) poses[o->header.stamp]=o;
    }
    if (poses.empty()) throw std::runtime_error("no odometry");
    fs::path out(argv[2]);
    if (!fs::create_directories(out)) throw std::runtime_error("use a new output directory");
    std::unique_ptr<audit::ForestAudit> reference;
    if (forest) {
        cfg.blind=0.2;
        cfg.range=12;
        cfg.cache_blocks=32;
        reference=std::make_unique<audit::ForestAudit>(out/"audit.csv");
    }
    Mapper map(cfg,(out/"history.sqlite").string(),"replay/world");
    const int z=map.grid({0,0,std::stod(argv[8])})[2];
    std::ofstream log(out/"frames.csv"), planes(out/"slice.bin",std::ios::binary);
    std::ofstream evidence(out/"observations.csv");
    evidence.exceptions(std::ios::failbit|std::ios::badbit);
    evidence<<"frame,stamp_ns,hit_cells,mixed_cells,clear_cells,grazed_cells,prior_free_hits,bytes,fine_bytes,fine_shift,fine_visits,fine_fused,fine_ms,fine_ray_ms,fine_rays,fine_hits,fine_counted,near_parent_passes,handoffs,pass_cells,fine_pass_cells,fast_skips,fine_fast_skips,sorted_rays,sort_ms,scratch_bytes,simd_rays,simd_packets,simd_slots,simd_active,block_runs\n";
    log.exceptions(std::ios::failbit|std::ios::badbit);
    planes.exceptions(std::ios::failbit|std::ios::badbit);
    log<<"frame,stamp_ns,x,y,z,lo_x,lo_y,lo_z,nx,ny,slice_z,res,points,rays,hits,visits,counted,fused,transitions,changed,writes,shift,restored,blocks_with_frontier,faces,ms,slide_ms,ray_ms,fusion_ms,history_ms,audit_ms\n";
    int frames=0,unmatched=0;
    size_t total=0;
    ros::Time prev;
    for (const auto& msg:rosbag::View(bag,rosbag::TopicQuery(argv[3]))) {
        auto c=msg.instantiate<Cloud>();
        if (!c) throw std::runtime_error("wrong cloud type");
        auto it=poses.find(c->header.stamp);
        if (it==poses.end()) { ++unmatched; continue; }
        if (frames && c->header.stamp<=prev) throw std::runtime_error("non-increasing cloud time");
        prev=c->header.stamp;
        auto scan=decode(*c,*it->second,"world",offset);
        auto start=std::chrono::steady_clock::now();
        auto s=map.integrate(scan.origin,scan.points,prev.toNSec());
        double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
        auto verify_start=std::chrono::steady_clock::now();
        if (reference) reference->verify(frames,map,scan,s);
        double audit_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-verify_start).count();
        size_t hits=0,mixed=0,clear=0,grazed=0,appearing=0;
        if (auto* f=map.observations().frame()) {
            f->forEachObserved([&](Index,Evidence e) {
                hits+=e.hit; mixed+=e.hit && e.crossed; clear+=e.clearVote();
                grazed+=!e.hit && !e.qualified; appearing+=e.hit && e.before==State::Free;
            });
            if (f->stampNs()!=prev.toNSec() || hits!=f->hits().size() || f->shadowsBuilt())
                throw std::runtime_error("observation metadata mismatch");
        }
        evidence<<frames+1<<','<<prev.toNSec()<<','<<hits<<','<<mixed<<','<<clear<<','<<grazed<<','
                <<appearing<<','<<map.observations().payloadBytes()<<','
                <<(map.fineMap()?map.fineMap()->grid().observations().payloadBytes():0)<<','
                <<s.fine_shifted<<','<<s.fine_visits<<','<<s.fine_fused<<','<<s.fine_ms
                <<','<<s.fine_ray_ms<<','<<s.fine_rays<<','<<s.fine_hits<<','<<s.fine_counted
                <<','<<s.near_parent_passes<<','<<s.handoffs
                <<','<<s.pass_cells<<','<<s.fine_pass_cells<<','<<s.fast_skips<<','<<s.fine_fast_skips
                <<','<<s.sorted_rays<<','<<s.sort_ms<<','<<s.scratch_bytes<<','<<s.simd_rays<<','<<s.simd_packets
                <<','<<s.simd_slots<<','<<s.simd_active<<','<<s.block_runs<<'\n';
        auto w=map.window();
        int nx=w.hi[0]-w.lo[0],ny=w.hi[1]-w.lo[1];
        auto idx=[&](Index g){ return (g[0]-w.lo[0])*ny+(g[1]-w.lo[1]); };
        std::vector<uint8_t> flags(nx*ny),prob(nx*ny,255);
        for (auto p:scan.points) {
            double len=std::hypot(p[0]-scan.origin[0],p[1]-scan.origin[1],p[2]-scan.origin[2]);
            if (!(len>cfg.blind && len<=cfg.range)) continue;
            Index g=map.grid(p);
            if (g[2]==z && map.contains(g)) flags[idx(g)]|=4;
        }
        if (w.lo[2]<=z && z<w.hi[2]) {
            Box slab=w; slab.lo[2]=z; slab.hi[2]=z+1;
            for (auto run:map.historyMap().known(slab)) flags[idx(run.begin)]|=int(run.value);
            for (int x=w.lo[0];x<w.hi[0];++x) for (int y=w.lo[1];y<w.hi[1];++y) {
                Index g{x,y,z};
                prob[idx(g)]=uint8_t(std::lround(254./(1.+std::exp(-map.logOdds(g)))));
            }
        }
        int blocks=0,faces=0;
        std::optional<Block> cursor;
        for (;;) {
            auto page=map.historyMap().pending(cursor,128);
            if (page.empty()) break;
            for (auto item:page) {
                cursor=item.block; ++blocks; faces+=item.faces;
                auto b=item.block;
                if (b[2]!=blockOf({0,0,z})[2] || !map.contains({N*b[0],N*b[1],z})) continue;
                for (const auto& f:map.historyMap().candidates(b))
                    if (f.face.g[2]==z && f.face.dir<4) flags[idx(f.face.g)]|=8;
            }
        }
        planes.write(reinterpret_cast<char*>(flags.data()),flags.size());
        planes.write(reinterpret_cast<char*>(prob.data()),prob.size());
        log<<++frames<<','<<prev.toNSec()<<','<<std::setprecision(10);
        for (auto v:scan.origin) log<<v<<',';
        for (auto v:w.lo) log<<v<<',';
        log<<nx<<','<<ny<<','<<z<<','<<cfg.resolution<<','<<scan.points.size()<<','<<s.rays<<','<<s.hits
           <<','<<s.visits<<','<<s.counted<<','<<s.fused<<','<<s.transitions<<','<<s.written.voxels
           <<','<<s.written.rows_written<<','<<s.shifted<<','<<s.restored<<','<<blocks<<','<<faces<<','<<ms<<','
           <<s.slide_ms<<','<<s.ray_ms<<','<<s.fusion_ms<<','<<s.history_ms<<','<<audit_ms<<'\n';
        total+=s.written.voxels;
    }
    planes.close(); log.close();
    std::cout<<"frames="<<frames<<" unmatched="<<unmatched<<" changed="<<total<<"\n";
    if (forest && (frames!=61 || unmatched)) throw std::runtime_error("incomplete forest replay");
    return frames ? 0 : 1;
} catch (const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
