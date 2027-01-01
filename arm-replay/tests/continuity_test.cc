// Synthetic observations with known rigid transforms; no sensor recordings.
// Revisit recovery is tested independently of the Kalman update and loop closure.
#include "resume_scan.h"
#include <Eigen/Geometry>
#include <algorithm>
#include <iomanip>
#include <iostream>
#include <random>
#include <cmath>
using namespace lightning::resume_scan;
struct Case {
    std::mt19937 rng;
    Samples world;
    explicit Case(unsigned seed):rng(seed){
        std::uniform_real_distribution<double> a(-11.,11.),z(-.8,3.);
        for(int i=0;i<1150;++i) {
            double x=a(rng),y=a(rng),h=z(rng);
            switch(i%5){
                case 0:h=-1.+x*.03;break;
                case 1:y=4.+x*.12;break;
                case 2:x=5.+y*.02;break;
                case 3:y=-5.2;break;
                default:x=std::round(x/3.)*3.;y=std::round(y/4.)*4.;break;
            }
            world.emplace_back(x,y,h);
        }
    }
    Samples view(Vec p,Mat r){
        std::normal_distribution<double> g;
        std::uniform_real_distribution<double> a(-10.,10.);
        Samples obs;obs.reserve(world.size());
        for(size_t i=0;i<world.size();++i) {
            Vec x=world[i]-p;
            if(x.squaredNorm()<1.44)continue;
            Vec local=r.transpose()*x;
            local+=Vec(g(rng),g(rng),g(rng))*.018;
            if(i%19==0)local=Vec(a(rng),a(rng),a(rng)*.35);
            obs.push_back(local);
        }
        std::shuffle(obs.begin(),obs.end(),rng);
        return obs;
    }
};
int main(){
    std::cout<<std::setprecision(9)<<"seed,kind,duration,accepted,before_m,after_m,before_rad,after_rad,held_inliers\n";
    for(int seed=0;seed<20;++seed){
        Case scene(51238+seed);
        const double theta=seed*.81;
        Vec v(.95*std::cos(theta),.95*std::sin(theta),.03);
        Tracker prior;
        for(int t=-6;t<=0;++t){
            Vec p=v*t*.20;Mat r=Mat::Identity();
            prior.Keep(200.+t*.20,p,r,v,scene.view(p,r));
        }
        for(int which=0;which<5;++which){
            double dt=which==4?.15:which==3?1.4:which==2?2.1:.75;
            Mat r=Eigen::AngleAxisd(which==2?.19:.073,Vec::UnitZ()).toRotationMatrix();
            Vec p=dt*v;
            if(which==3)p=.15*v;
            Mat ref=which==0?r:Mat::Identity();
            Vec guess=which==0?p:.48*v;
            Tracker h=prior;h.lost=dt-.1;
            Report report;
            auto input=scene.view(p,r);
            double d=(guess-p).norm(),turn=Eigen::AngleAxisd(r*ref.transpose()).angle();
            bool pass=h.Propose(200.+dt,input,guess,ref,report);
            double e=(guess-p).norm(),err=Eigen::AngleAxisd(r*ref.transpose()).angle();
            if(!std::isfinite(e+err)||std::abs(ref.determinant()-1.)>1.e-6)return 3;
            if(!pass&&(std::abs(d-e)>1.e-10||std::abs(turn-err)>1.e-10))return 4;
            if(which==4&&pass)return 5;
            std::cout<<seed<<','<<which<<','<<dt<<','<<pass<<','<<d<<','<<e<<','<<turn<<','<<err<<','<<report.inliers<<'\n';
        }
    }
}
