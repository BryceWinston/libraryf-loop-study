// Analytic repeat-visit test. No sensor recording or map needed.
// Rotated ramps at different grades, as well as separate, overlapping decks.
#include "revisit_grade.hpp"
#include <Eigen/Geometry>
#include <iostream>
#include <random>
#include <iomanip>
#include <cmath>
using namespace lightning;
using V=Eigen::Vector3d;
struct Point {double x,y,z;};
bool run(int seed,double grade,double bias,double deck){
    namespace rg=revisit_grade;
    rg::History data;rg::Options opt;
    std::mt19937 g(seed*557293u+21013u);
    std::uniform_real_distribution<double> dx(-5.,5.),dy(-2.2,2.2);
    std::normal_distribution<double> noise;
    const int frames=58;
    auto r=Eigen::AngleAxisd(.519*seed,V::UnitZ()).toRotationMatrix();
    wall_graph::Series path,adjust;
    for(int pass=0;pass<2;++pass)for(int h=0;h<frames;++h){
        // Continue the path from the other direction. The simulated drift
        // grows smoothly on the return, from zero at the turn to its peak.
        int k=pass?frames-1-h:h;
        double x=k*1.52,y=.14*std::sin(x*.07)+.18*pass;
        auto floor=[&](double a,double b){return .021*b+grade*a+.021*std::sin(.12*a);};
        double err=pass*bias*h/(frames-1);
        V pose=r*V(x,y,1.05+floor(x,y)+pass*deck+err);
        std::vector<Point> p;
        for(int i=0;i<1070;++i){
            double a=dx(g),b=dy(g);
            double z=floor(x+a,y+b)-floor(x,y)-1.05+.008*noise(g);
            if(i%149==0)z+=.4;
            p.push_back({a,b,z});
        }
        if(!data.Add(int(path.size()),pose,r,p,opt))return false;
        path.push_back(pose);
    }
    rg::Summary info;
    bool ok=rg::solve(data,path,opt,adjust,info);
    double before=0.,after=0.,change=0.;
    const int used=frames-16;
    for(int j=0;j<used;++j){
        int i=2*frames-1-j;
        double gt=deck+.18*.021;
        double a=path[i].z()-path[j].z()-gt;
        double b=ok?a+adjust[i].z()-adjust[j].z():a;
        before+=a*a;after+=b*b;change=std::max(change,std::abs(a-b));
    }
    before=std::sqrt(before/used);after=std::sqrt(after/used);
    std::cout<<seed<<','<<grade<<','<<bias<<','<<deck<<','<<ok<<','<<info.held<<','<<before<<','<<after<<','<<change<<'\n';
    return std::isfinite(before+after) && (!ok || after<before);
}
int main(){
    std::cout<<std::setprecision(10)<<"seed,grade,bias_m,separate_deck_m,applied,held,raw_rms,final_rms,peak_change\n";
    int good=0,count=0;
    for(int seed=0;seed<6;++seed)for(double grade:{0.,.04,.085,.16})
        for(int test=0;test<4;++test){
            ++count;good+=run(seed,grade,test==1?.048:test==2?-.070:0.,test==3?3.35:0.);
        }
    return good==count?0:1;
}
