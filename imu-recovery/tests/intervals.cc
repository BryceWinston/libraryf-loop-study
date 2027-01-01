#include "common/imu.h"
#include "core/lio/resume_scan.h"
#include <array>
#include <cassert>
#include <deque>
#include <iostream>
#include <limits>
#include <cmath>
using namespace lightning;
namespace lightning {
struct MeasureGroup {double lidar_end_time_=0.;std::deque<IMUPtr> imu_;};
#include "relative_attitude.inc"
}
struct Message{
 std::array<double,9> orientation_covariance{};
 struct {double x,y,z,w;} orientation;
};
static constexpr double dt=.005;
IMUPtr read(double t,double yaw_rate,int condition,double world){
 auto p=std::make_shared<IMU>();
 p->angular_velocity={0.,0.,yaw_rate};p->timestamp=t;
 const double yaw=condition==1 ? 0. : world+yaw_rate*t;
 Message m;
 double sign=condition==2 && std::llround(t/dt)%2 ? -1.:1.;
 m.orientation={0.,0.,sign*std::sin(.5*yaw),sign*std::cos(.5*yaw)};
 if(condition==3)m.orientation_covariance[0]=-1.;
 if(condition==4)m.orientation.w=std::numeric_limits<double>::quiet_NaN();
 if(condition==5)m.orientation_covariance[8]=.4;
 if(condition==6)m.orientation={0,0,0,0};
 p->ReadAttitude(m);
 return p;
}
// Unknown absolute orientation. A linearly changing yaw rate gives an exact
// integral for the measured, time-bracketed interval under test.
int check_short_rates(){
    int trials=0;
    for(double offset:{-.25,0.,.18})for(double rate:{-1.2,0.,2.})for(double slope:{-.3,.25})
    for(bool bracket:{false,true})for(double len:{.045,.17,.24,.33,.51,1.02}) {
        Vec3d bias{0.,0.,offset};
        auto sample=[&](double t){
            IMUPtr p=std::make_shared<IMU>();
            p->timestamp=t;p->angular_velocity.z()=offset+rate+slope*t;
            return p;
        };
        ShortRateInterval state;
        Mat3d result=Mat3d::Identity();double width=0.;
        MeasureGroup seed;seed.lidar_end_time_=1.;
        seed.imu_.push_back(sample(.995));
        assert(!state.Update(seed,sample(1.01),bias,result,width));
        MeasureGroup next;next.lidar_end_time_=1.+len+.02;
        const double t=next.lidar_end_time_;
        next.imu_.push_back(sample(1.005));
        if(!bracket)next.imu_.push_back(sample(t-.005));
        const bool ok=state.Update(next,sample(t+.005),bias,result,width);
        if(len>=.12 && len<.4) {
            assert(ok);
            const double theta=(t-1.)*(rate+.5*slope*(t+1.));
            assert((result-Eigen::AngleAxisd(theta,Vec3d::UnitZ()).toRotationMatrix()).norm()<1.e-9);
        } else assert(!ok);
        ++trials;
    }
    for(int mode=0;mode<7;++mode) {
        ShortRateInterval state;Mat3d result=Mat3d::Identity();double width=0.;
        auto rate_sample=[](double t){
            auto p=std::make_shared<IMU>();p->timestamp=t;p->angular_velocity.z()=.12;return p;
        };
        MeasureGroup seed;seed.lidar_end_time_=1.;
        seed.imu_.push_back(rate_sample(.999));
        assert(!state.Update(seed,rate_sample(1.002),Vec3d::Zero(),result,width));
        MeasureGroup m;m.lidar_end_time_=1.2;
        m.imu_.push_back(rate_sample(1.01));auto a=rate_sample(1.21);
        Vec3d bias=Vec3d::Zero();
        if(mode==0)a.reset();                 // no right boundary
        if(mode==1)a->angular_velocity.z()=std::numeric_limits<double>::quiet_NaN();
        if(mode==2)a->angular_velocity.x()=8.;
        if(mode==3)a->timestamp=1.09;         // cannot cover requested time
        if(mode==4)m.imu_.back()->attitude.setIdentity();
        if(mode==5)bias.y()=1.;
        if(mode==6)m.imu_.push_back(rate_sample(1.002));
        assert(!state.Update(m,a,bias,result,width));
        ++trials;
    }
    std::cout<<"verified rate paths "<<trials<<std::endl;
    return 0;
}


void check_rest() {
    int n=0;
    for(double v:{0.,.07,-.1,1.,-1.5})for(double heading:{0.,-.5,2.6}){
        resume_scan::Tracker history;
        const Vec3d target(v*std::cos(heading),v*std::sin(heading),0.);
        for(int j=0;j<7;++j){
            auto r=Eigen::AngleAxisd(heading,Vec3d::UnitZ()).toRotationMatrix();
            history.Keep(2.+.2*j,Vec3d(14.,-12.,1.)+.2*j*target,r,target,resume_scan::Samples(80,Vec3d::UnitX()));
        }
        const double t=history.recent.back().stamp;
        AttitudeInterval state;
        assert(!state.Restart(t+.1,t,history,false));
        bool expected=std::abs(v)<=.101;
        assert(state.Restart(t+.42,t+.1,history,true)==expected);
        assert(state.Restart(t+.9,t+.42,history,false)==expected);
        assert(!state.Restart(t+2.8,t+.9,history,false));
        state.Clear();
        assert(!state.Restart(t+3.,t+2.8,history,true));
        ++n;
    }
    std::cout<<"verified restart sequences "<<n<<std::endl;
}

int main(){
 check_rest();
 check_short_rates();
 int valid=0,invalid=0,normal=0;
 for(double world:{0.,1.,-2.3,3.1})for(double rate:{-.72,.27,1.4})for(int mode=0;mode<=6;++mode)
 for(double lost:{.015,.19,.51,1.09})for(bool bracket:{false,true}){
    AttitudeInterval state;Mat3d delta=Mat3d::Identity();double gap=-1.;
    for(int k=0;k<8;++k){
        MeasureGroup g;g.lidar_end_time_=.1*(k+1);
        for(int a=1;a<=20;++a)g.imu_.push_back(read(k*.1+a*dt,rate,mode,world));
        assert(!state.Update(g,read(g.lidar_end_time_+dt,rate,mode,world),delta,gap));
        ++normal;
    }
    MeasureGroup m;m.lidar_end_time_=.8+lost+.015;
    if(!bracket){
        m.imu_.push_back(read(.8+lost,rate,mode,world));
        m.imu_.push_back(read(m.lidar_end_time_,rate,mode,world));
    }else m.imu_.push_back(read(.815,rate,mode,world));
    auto next=read(m.lidar_end_time_+dt,rate,mode,world);
    bool take=state.Update(m,next,delta,gap);
    if((mode==0||mode==2)&&lost>=.12){
       assert(take);
       Mat3d ref=Eigen::AngleAxisd(rate*(lost+.015),Vec3d::UnitZ()).toRotationMatrix();
       assert((ref-delta).norm()<1.e-9);++valid;
    } else {assert(!take);++invalid;}
 }
 int accepted=0, rejected=0;
 for(double world:{-1.7,0.,2.1})for(double rate:{-.51,.24,1.2})for(bool bracket:{false,true})
 for(double shift:{-.63,.63,-1.0,1.0}){
    AttitudeInterval state;Mat3d delta=Mat3d::Identity();double width=0.;
    for(int k=0;k<8;++k){
       MeasureGroup g;g.lidar_end_time_=.1*(k+1);
       for(int a=1;a<=20;++a)g.imu_.push_back(read(k*.1+a*dt,rate,0,world));
       assert(!state.Update(g,read(g.lidar_end_time_+dt,rate,0,world),delta,width));
    }
    MeasureGroup g;g.lidar_end_time_=1.015;
    if(bracket)g.imu_.push_back(read(.815,rate,0,world));
    else g.imu_.push_back(read(1.015,rate,0,world+shift));
    if(state.Update(g,read(1.02,rate,0,world+shift),delta,width))++accepted;
    else ++rejected;
 }
 assert(accepted==0 && rejected==72);
 std::cout<<"short gap resets accepted "<<accepted<<" rejected "<<rejected<<std::endl;
 std::cout<<"verified normal "<<normal<<" assisted "<<valid<<" fallbacks "<<invalid<<std::endl;
}
