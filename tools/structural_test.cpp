// Deterministic geometry-only checks independent of the public recording.
// Compile with -I<patched-repo>/src -I/usr/include/eigen3.
#include "core/system/wall_graph.hpp"
#include <cassert>
#include <iostream>
#include <iomanip>

using namespace lightning::wall_graph;
struct Return {double x,y,z;};
static void scene(double world, int kind) {
    Config cfg;
    Stats stats;
    Streams scans;
    Series path,delta;
    const int frames=164;
    double sum=0.,before=0.;
    for(int i=0;i<frames;++i){
        const int j=i%82;
        double theta=360.*kDeg*j/82.;
        double yaw=2.8*kDeg*std::sin(2.*theta);
        if(kind==3)yaw=0.;
        auto attitude=Eigen::AngleAxisd(world+yaw,Vec::UnitZ()).toRotationMatrix();
        Vec position(26.*std::cos(theta),10.*std::sin(theta),.85*std::sin(theta));
        if(kind==2)position=Vec(i*1.6,0.,0.);
        position=Eigen::AngleAxisd(world,Vec::UnitZ())*position;
        path.push_back(position);
        std::vector<Return> cloud;
        // Independently sampled vertical surfaces of a non-square hall.
        // Switch visible families; omit one family in the negative control.
        std::vector<int> axes={0};
        if(kind!=1)axes.push_back(1);
        for(int axis:axes){
            double wall=axis==0?(std::cos(theta)>0.?32.:-32.):(std::sin(theta)>0.?15.:-15.);
            double sep=axis==0?wall-26.*std::cos(theta):wall-10.*std::sin(theta);
            for(int a=-22;a<=22;++a)for(int h=0;h<5;++h){
                double tilt=.004*std::sin(2*a+h);
                double u=.39*a,v=sep+tilt;
                cloud.push_back({axis==0?v:u,axis==0?u:v,1.+.91*h});
            }
        }
        if(kind==4)cloud.clear();
        scans.Add(i,attitude,cloud,cfg);
        sum+=yaw;before+=yaw*yaw;
    }
    const auto input=path;
    bool apply=Estimate(path,scans.lines,cfg,stats,delta);
    assert(input==path);
    std::cout<<std::fixed<<std::setprecision(4)<<"heading="<<world/kDeg<<" case="<<kind
          <<" applied="<<apply<<" support="<<stats.anchors<<" repeats="<<stats.peers;
    if(kind==1 || kind==2 || kind==4){
        assert(!apply && delta.empty());
    }else if(kind==0) {
        assert(apply && delta.size()==frames);
        // Compare angular residuals to the known drift, modulo the global gauge.
        double mse=0.,mean=0.;
        for(int i=0;i<frames;++i){
            double yaw=2.8*kDeg*std::sin(2.*360.*kDeg*(i%82)/82.);
            assert(delta[i].allFinite());
            mse+=(yaw+delta[i].z())*(yaw+delta[i].z());
            mean+=yaw+delta[i].z();
        }
        double a=std::sqrt(std::max(0.,before/frames-std::pow(sum/frames,2)))/kDeg;
        double b=std::sqrt(std::max(0.,mse/frames-std::pow(mean/frames,2)))/kDeg;
        std::cout<<" rms_deg="<<a<<" -> "<<b;
        assert(b<a*.65);
    }else{
        if(apply)assert(stats.yaw<.2*kDeg && stats.travel<.2);
    }
    std::cout<<" PASS"<<std::endl;
}
int main(){
    for(double t:{13.,44.,-63.})for(int k=0;k<5;++k)scene(t*kDeg,k);
    Stats s; Series correction;
    assert(!Estimate(Series(23,Vec::Zero()),{},Config{},s,correction));
    std::cout<<"short sequence skipped PASS\n";
}
