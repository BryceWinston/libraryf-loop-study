// Probe the scan geometry before testing any new pose-only optimizer.
// No changes to frames, maps or cloud exports.
#include "wall_graph.hpp"
#include "revisit_grade.hpp"
namespace rg=lightning::revisit_grade;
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
    if(n<3||n>13)return 8;
    rg::Options cfg;
    double *par[]={&cfg.side,&cfg.radius,&cfg.max_range,&cfg.rms,&cfg.planarity,&cfg.z_prior,&cfg.tilt_prior,&cfg.step,&cfg.delta,&cfg.weight};
    for(int j=3;j<n;++j)*par[j-3]=std::stod(args[j]);
    for(int a=1;a<2;++a) {
        std::string lab(args[a]);
        std::ifstream s("readback/"+lab+"/maps/views.xyzbin",std::ios::binary);
        char x[8];if(!s.read(x,8)||std::memcmp(x,"LIOVIEW1",8))return 2;
        unsigned count=get<unsigned>(s);
        if(!count||count>8192)return 2;
        Series path;

        rg::History samples;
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


            if(!samples.Add(i,t,q.toRotationMatrix(),pts,cfg))return 7;
            path.push_back(t);
        }
        Series changes;rg::Summary info;
        bool ok=rg::solve(samples,path,cfg,changes,info);
        std::ofstream out(args[2]);if(!out)return 11;out<<std::setprecision(17);
        if(ok)for(auto &v:changes)out<<v.transpose()<<"\n";
        std::cout<<args[2]<<" "<<lab<<" "<<ok<<" paired "<<info.matched<<"/"<<info.tiles
           <<" n "<<info.proposals<<" used "<<info.accepted<<" held "<<info.held<<" loss "<<info.initial<<" -> "<<info.final
           <<" max "<<info.fit.peak<<" jump "<<info.fit.jump<<" tilt "<<info.fit.tilt<<" turn "<<info.fit.spin<<std::endl;
    }
}
