// Probe the scan geometry before testing any new pose-only optimizer.
// No changes to frames, maps or cloud exports.
#include "wall_graph.hpp"
#include "long_planes.hpp"
namespace lp=lightning::long_planes;
#include <fstream>
#include <iomanip>
#include <iostream>
#include <cstring>
using namespace lightning::wall_graph;
struct P3{float x,y,z;};
template<class T>T get(std::ifstream &s) {
    T v;if(!s.read(reinterpret_cast<char*>(&v),sizeof v))throw std::runtime_error("unexpected EOF");
    return v;
}
int main(int n,char **args){
    if(n<3||n>14)return 8;
    lp::Config cfg;
    double *par[]={&cfg.pos,&cfg.relative,&cfg.angle,&cfg.anchor,&cfg.yaw,&cfg.peer,&cfg.floor,&cfg.reach,&cfg.fit,&cfg.min_length,&cfg.min_extent};
    for(int j=3;j<n;++j)*par[j-3]=std::stod(args[j]);
    for(int a=1;a<2;++a) {
        std::string lab(args[a]);
        std::ifstream s("readback/"+lab+"/maps/views.xyzbin",std::ios::binary);
        char x[8];if(!s.read(x,8)||std::memcmp(x,"LIOVIEW1",8))return 2;
        unsigned count=get<unsigned>(s);
        if(!count||count>8192)return 2;
        Series path;
        Streams buffer;Config params;
        lp::Samples samples;
        for(unsigned i=0;i<count;++i){
            if(i!=get<unsigned>(s))return 3;
            unsigned m=get<unsigned>(s);if(!m||m>1000000)return 3;
            get<double>(s);
            Vec t;Eigen::Quaterniond q;
            for(int k=0;k<3;++k)t[k]=get<double>(s);
            for(int k=0;k<4;++k)q.coeffs()[k]=get<double>(s);
            if(!t.allFinite()||std::abs(q.norm()-1.)>1.e-7)return 4;
            std::vector<P3> pts(m);
            if(!s.read((char*)pts.data(),sizeof(P3)*m))return 5;
            const size_t previous=buffer.lines.size();
            buffer.Add(i,q.toRotationMatrix(),pts,params);
            if(!samples.Add(i,q.toRotationMatrix(),t,pts,cfg))return 7;
            path.push_back(t);
        }
        Series changes;lp::Report info;std::vector<lp::Face> groups;
        bool ok=lp::Estimate(path,buffer,samples,cfg,changes,info,&groups);
        std::ofstream out(args[2]);if(!out)return 11;out<<std::setprecision(17);
        if(ok)for(auto &v:changes)out<<v.transpose()<<"\n";
        std::cout<<lab<<" "<<ok<<" planes "<<info.tracks[0]<<"/"<<info.tracks[1]<<" samples "<<info.points
           <<" n "<<info.count<<" held "<<info.checks<<" loss "<<info.cost<<" -> "<<info.final<<" max "<<info.peak
           <<" d "<<info.jump<<" yaw "<<info.turn/kDeg<<" bend "<<info.bend/kDeg<<" h "<<(info.direction+info.change)/kDeg<<std::endl;
        for(auto& f:groups){
            std::cout<<"  "<<f.group<<" ("<<f.center.transpose()<<") dir "<<f.slope/kDeg<<" span "<<f.span<<" n "<<f.data.size()<<std::endl;
        }
    }
}