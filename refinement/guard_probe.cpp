#include "core/system/structure_guard.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <cstring>
using namespace lightning::wall_graph;
struct XYZ {float x,y,z;};
template<class T> T field(std::ifstream& f) {
    T x;
    if(!f.read(reinterpret_cast<char*>(&x),sizeof x))throw std::runtime_error("truncated audit file");
    return x;
}
int main(int argc,char**argv){
    if(argc<3)return 1;
    Config cfg;
    if(argc>3)cfg.turn=std::stod(argv[3]);
    if(argc>4)cfg.yaw=std::stod(argv[4]);
    if(argc>5)cfg.travel=std::stod(argv[5]);
    if(argc>6)cfg.prior=std::stod(argv[6]);
    if(argc>7)cfg.close=std::stod(argv[7]);
    if(argc>8)cfg.line=std::stod(argv[8]);
    std::ifstream f(argv[1],std::ios::binary);char header[8];
    if(!f.read(header,8)||std::memcmp(header,"LIOVIEW1",8))return 2;
    unsigned n=field<unsigned>(f);if(n>8192)return 2;
    Streams s;Series path,refinement,level;
    std::vector<lightning::level_fit::Evidence> data;
    for(unsigned i=0;i<n;++i){
        if(field<unsigned>(f)!=i)return 3;
        unsigned m=field<unsigned>(f);if(!m||m>1000000)return 3;
        field<double>(f);
        Vec p;
        Eigen::Quaterniond q;
        for(int j=0;j<3;++j)p[j]=field<double>(f);
        for(int j=0;j<4;++j)q.coeffs()[j]=field<double>(f);
        if(!p.allFinite()||std::abs(q.norm()-1.)>1.e-7)return 4;
        std::vector<XYZ> cloud(m);
        if(!f.read(reinterpret_cast<char*>(cloud.data()),m*sizeof(XYZ)))return 5;
        path.push_back(p);
        size_t first=s.lines.size();
        s.Add(int(i),q.toRotationMatrix(),cloud,cfg);
        lightning::level_fit::Collect(int(i),q.toRotationMatrix(),cloud,s.lines,first,data);
    }
    Stats ds;
    lightning::level_fit::Report report;
    auto decision=lightning::structure_guard::Adjust(path,s,data,cfg,ds,report,refinement,level);
    bool accepted=decision.planar;
    std::cout<<std::setprecision(4)<<"apply "<<accepted<<" support "<<ds.surfaces<<" "<<ds.anchors
       <<" axes "<<ds.dir1<<"/"<<ds.dir2<<" links "<<ds.peers
       <<" err "<<ds.err0<<" -> "<<ds.err1<<" travel "<<ds.travel
       <<" step "<<ds.worst_step<<" yaw "<<ds.yaw/kDeg<<" heading "<<ds.heading/kDeg<<"\n";
    bool use=decision.tilted;
    std::cout<<"tilt "<<use<<" planes "<<data.size()<<" residual "<<report.before<<" -> "<<report.after
        <<" correction "<<report.max_shift<<" slope "<<report.max_angle/kDeg<<" step "<<report.delta_angle/kDeg<<"\n";
    std::ofstream output(argv[2]);
    output<<std::setprecision(17);
    for(size_t i=0;i<n;++i){
        Vec d=Vec::Zero(),v=Vec::Zero();
        if(accepted)d=refinement[i];
        if(use)v=level[i];
        output<<accepted<<" "<<use<<" "<<d.transpose()<<" "<<v.transpose()<<"\n";
    }
    return output.good()?0:7;
}
