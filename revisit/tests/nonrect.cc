// Stress the structure solve with families of known walls; no recorded geometry.
// Unit test only. Oblique walls stay physically oblique. Variable heading and rectangular scale.
#include "wall_graph.hpp"
#include "long_planes.hpp"
#include <cmath>
#include <vector>
#include <iostream>
#include <random>
#include <iomanip>
using namespace lightning;
using V=Eigen::Vector3d;
using M=Eigen::Matrix3d;
struct Point {double x,y,z;};
struct Outcome {
    bool apply;
    double pre,post,tilt,avg;
    int planes;
};
Outcome test(int seed,double skew,double amplitude,bool rectangular) {
    std::mt19937 random(seed+84682);
    std::normal_distribution<double> eps;
    const double main=(17.0*seed+9.2)*wall_graph::kDeg;
    std::vector<V> true_positions;
    std::vector<double> angle_errors;
    wall_graph::Series path,delta;
    wall_graph::Streams hints;
    wall_graph::Config base;
    long_planes::Samples samples;
    long_planes::Config cfg;
    const double a=38.+double(seed%4)*8.,b=51.+double(seed%3)*6.;
    const V u(std::cos(main),std::sin(main),0.);
    const double angle=main+(90.+skew)*wall_graph::kDeg;
    const V v(std::cos(angle),std::sin(angle),0.);
    const V origin(-21.+seed*3.,45.-seed*8.,.23);
    V wall[]={origin,origin+a*u,origin+a*u+b*v,origin+b*v};
    for(int cycle=0;cycle<2;++cycle)for(int m=0;m<(rectangular?4:1);++m) {
        V start=wall[m],d=wall[(m+1)%4]-start;
        double len=d.norm();
        V forward=d.normalized(),normal=forward.cross(V::UnitZ());
        int count=std::max(29,int(len/1.5));
        for(int n=0;n<count;++n) {
            int ix=int(path.size());
            double s=(n+.5)*len/count;
            V scanner=start+s*forward+(7.+.2*std::sin(.7*ix))*normal;
            true_positions.push_back(scanner);
            double heading=.7*amplitude*std::sin(.045*ix)*wall_graph::kDeg;
            angle_errors.push_back(heading);
            V pos=scanner+amplitude*(.23*std::sin(.071*ix)*u+.21*std::sin(.021*ix)*v);
            path.push_back(pos);
            M r=Eigen::AngleAxisd(heading,V::UnitZ()).toRotationMatrix();
            std::vector<Point> pts;
            for(int k=0;k<640;++k){
                double dist=std::clamp(s+std::uniform_real_distribution<double>(-11.,11.)(random),.05,len-.05);
                V x=start+dist*forward+V::UnitZ()*std::uniform_real_distribution<double>(1.,9.)(random)
                    +.012*eps(random)*normal-scanner;
                pts.push_back({x.x(),x.y(),x.z()});
            }
            hints.Add(ix,r,pts,base);
            if(!samples.Add(ix,r,pos,pts,cfg))throw std::runtime_error("budget");
        }
    }
    long_planes::Report status;
    bool ok=long_planes::Estimate(path,hints,samples,cfg,delta,status);
    double before=0.,after=0.,turn=0.;
    for(size_t i=0;i<path.size();++i){
        V p=path[i]-true_positions[i];
        V corr=ok?delta[i]:V::Zero();
        before+=p.squaredNorm();
        after+=(p+V(corr.x(),corr.y(),0.)).squaredNorm();
        turn+=std::pow(angle_errors[i]+corr.z(),2.);
    }
    const double n=path.size();
    return {ok,std::sqrt(before/n),std::sqrt(after/n),std::sqrt(turn/n)/wall_graph::kDeg,status.peak,status.planes};
}
int main(){
    std::cout<<std::setprecision(9)<<"seed,axes,skew_deg,drift,applied,raw_rms,post_rms,yaw_rms,peak,planes\n";
    for(int seed=0;seed<5;++seed)for(double skew:{0.,1.,2.5,6.,15.,35.})for(double amp:{0.,1.}){
        auto d=test(seed,skew,amp,true);
        std::cout<<seed<<",2,"<<skew<<","<<amp<<","<<d.apply<<","<<d.pre<<","<<d.post
                 <<","<<d.tilt<<","<<d.avg<<","<<d.planes<<"\n";
    }
    for(int seed=0;seed<5;++seed){
        auto d=test(seed,0.,1.,false);
        std::cout<<seed<<",1,0,1,"<<d.apply<<","<<d.pre<<","<<d.post<<","<<d.tilt<<","<<d.avg<<","<<d.planes<<"\n";
    }
}
