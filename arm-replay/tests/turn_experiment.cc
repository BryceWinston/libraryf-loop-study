// Rigid transformations are known in this unit test only. Do not transfer
// these values to the estimator. Test before the EKF and any graph update.
#include "resume_scan.h"
#include <Eigen/Geometry>
#include <cmath>
#include <algorithm>
#include <random>
#include <iostream>
#include <iomanip>
#include <stdexcept>
using namespace lightning::resume_scan;
struct Map {
    Samples world;
    std::mt19937 rng;
    explicit Map(int seed):rng(seed) {
        std::uniform_real_distribution<double> coord(-10.,10.),height(-1.25,3.);
        for(int i=0;i<2100;++i) {
            double x=coord(rng),y=coord(rng),z=height(rng);
            switch(i%8) {
              case 0:case 1:z=-1.0+.04*x;break;
              case 2:x=5.7+.03*y;break;
              case 3:y=7.4-.18*x;break;
              case 4:x=-4.2; break;
              case 5:x=std::round(x*.4)*2.5;y=std::round(y*.5)*2.;break;
              case 6:y=-6.6+.03*x;break;
            }
            world.emplace_back(x,y,z);
        }
    }
    Samples observation(Vec origin,Mat r,int omit=0) {
        Samples in;
        std::normal_distribution<double> noise;
        std::uniform_real_distribution<double> rand(-13.,13.);
        for(size_t i=0;i<world.size();++i) {
            Vec d=world[i]-origin;
            if(d.squaredNorm()<1.44||d.squaredNorm()>210.||rng()%4==1)continue;
            Vec v=r.transpose()*d+.022*Vec(noise(rng),noise(rng),noise(rng));
            if(omit && v[1]<-.3)continue;
            if(i%12==3)v=Vec(rand(rng),rand(rng),rand(rng)*.21);
            in.push_back(v);
        }
        std::shuffle(in.begin(),in.end(),rng);
        if(in.size()>1100)in.resize(1100);
        return in;
    }
};
Mat yaw(double q){return Eigen::AngleAxisd(q,Vec::UnitZ()).toRotationMatrix();}
int main(){
    std::cout<<std::setprecision(10)<<"seed,case,dt,accepted,before_m,after_m,before_deg,after_deg,validated,position_decay\n";
    constexpr double k=3.14159265358979323846/180.;
    for(int i=0;i<24;++i) {
        Map map(384931+17*i);
        Tracker history;
        double heading=.57*i;
        Vec v=yaw(heading)*Vec(.67+.31*(i%4),.02,.005);
        for(int j=-6;j<=0;++j) {
            Vec p=v*(j*.2);
            history.Keep(100.+j*.2,p,yaw(heading),v,map.observation(p,yaw(heading)));
        }
        for(int trial=0;trial<9;++trial) {
            double dt=1.04+.29*(i%6);
            double rot=(i%2?1.:-1.)*k*(trial==1?30.:trial==2?55.:trial==3?66.:trial==4?52.:trial==5?10.:0.);
            if(trial==3)dt=2.3;
            if(trial==8)dt=.2;
            Mat r=yaw(heading+rot);
            double blend=.25+.12*(i%5);
            Vec p=dt*((1.-blend)*v+blend*yaw(rot)*v);
            if(trial==5)p=v*.12;
            Mat guess_r=yaw(heading+(trial==0?rot:rot*.08));
            Vec guess=trial==0?p:.44*v;
            auto input=map.observation(p,r,trial==4);
            if(trial==6)input.resize(100);
            if(trial==7)for(auto&x:input)x.z()+=20.;
            auto h=history;h.lost=dt-.1;Report report;
            double pre=(guess-p).norm(),before=Eigen::AngleAxisd(guess_r*r.transpose()).angle()/k;
            bool ok=h.Propose(100.+dt,input,guess,guess_r,report);
            double post=(guess-p).norm(),after=Eigen::AngleAxisd(guess_r*r.transpose()).angle()/k;
            if(!std::isfinite(post+after)||std::abs(guess_r.determinant()-1.)>1.e-6)return 1;
            if(!ok && (std::abs(post-pre)>1.e-8||std::abs(after-before)>1.e-7))return 2;
            if(trial>=6 && ok)return 3;
            std::cout<<i<<','<<trial<<','<<dt<<','<<ok<<','<<pre<<','<<post<<','<<before<<','<<after<<','<<report.inliers<<','<<(post>pre+.01)<<'\n';
        }
    }
    return 0;
}
