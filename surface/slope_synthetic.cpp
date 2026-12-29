// Independent ground and height consistency experiments. All coordinates
// and scanner poses are synthesized here. No control or transport code.
#include "surface_links.hpp"
#include <random>
#include <iostream>
#include <iomanip>
#include <array>
#include <cmath>
using namespace lightning;
using namespace lightning::surface_links;
struct XYZ {float x,y,z;};
double terrain(int k,double x,double y){
    if(k==2||k==6)return .083*x-.09*y+.45*std::sin(y/3.);
    return .027*x-.021*y+.069*std::sin(x/1.7)+.140*std::cos(.4*y);
}
int main(int argc,char**argv){
    int seed=argc>1?std::stoi(argv[1]):570071;
    int runs=argc>2?std::stoi(argv[2]):10;
    std::cout<<"id,kind,count,used,links,checks,absolute_before,absolute_after,pair_before,pair_after,peak,jump,tilt0,tilt1,cloud0,cloud1,pair_cloud0,pair_cloud1\n";
    for(int rep=0;rep<runs;++rep)for(int kind=0;kind<16;++kind){
        int cycle=kind==7?18:84,n=2*cycle;
        Config cfg;
        std::mt19937 gen(32749*rep+seed+kind);
        std::uniform_real_distribution<double> u(0.,1.);
        std::normal_distribution<double> g(0.,1.);
        Series path,truePos,dz;
        Series tilt,clouds;
        std::vector<Cells> map(n);
        double width=11.+u(gen)*9.,depth=13.+u(gen)*10.;
        double orientation=u(gen)*6.28;
        double phase=u(gen)*6.28;
        double change=.038+.069*u(gen);
        for(int i=0;i<n;++i){
            int lap=i/cycle;
            double a=6.283185307179586*(i%cycle)/cycle;
            double X=width*std::cos(a),Y=depth*std::sin(a);
            double x=X*std::cos(orientation)-Y*std::sin(orientation);
            double y=X*std::sin(orientation)+Y*std::cos(orientation);
            if(kind==4&&lap)x+=85.;
            if(lap){x+=.12*std::cos(phase+2*a);y+=.15*std::sin(a);}
            double offset=kind==5&&lap?2.4:0.;
            double h=terrain(kind,x,y)+.71+offset;
            truePos.emplace_back(x,y,h);
            double err=change*(.69*lap+.38*std::sin(.5*a+phase+lap*3.14));
            if(kind==0||kind==4||kind==5||kind==6||kind==9||kind==11||kind==14)err=0.;
            if(kind==8)err*=1.35;
            path.emplace_back(x,y,h+err);
            std::vector<XYZ> data;
            int m=kind==3?75:1090;
            const double ex=kind<10||kind==14?0.:.0045*std::cos(.5*a+lap*3.14);
            const double ey=kind<10||kind==14?0.:.0033*std::sin(.5*a+lap*3.14);
            tilt.emplace_back(ex,ey,0.);
            Eigen::Vector3d v(ey,-ex,0.);
            Eigen::Matrix3d rot=Eigen::Matrix3d::Identity();
            if(v.norm()>1.e-9)rot=Eigen::AngleAxisd(std::atan(v.norm()),v.normalized()).toRotationMatrix();
            const bool longScan=kind==13||kind==14||kind==15;
            for(int j=0;j<m;++j){
                double dx=6.*u(gen)-3.,dy=4.5*u(gen)-2.25;
                if(longScan){dx*=1.37;dy*=1.28;}
                double z=terrain(kind,x+dx,y+dy)+offset-h+.005*g(gen);
                if((kind==14||kind==15)&&lap&&dx>.6&&dy<.0)z+=.10;
                if(kind==8&&u(gen)<.16)z+=.44*u(gen);
                if(kind==9&&lap)z+=.42+u(gen)*.36;
                data.push_back({float(dx),float(dy),float(z)});
            }
            Scan(data,rot,path.back(),cfg,map[i]);
        }
        auto links=Collect(path,map,cfg);
        Result res;
        bool done=Solve(path,links,cfg,dz,res);
        if(!done)dz.assign(n,Vec::Zero());
        if(dz.size()!=path.size()||(res.jump>.046&&done))return 7;
        double err[4]={};
        double slopes[6]={};
        for(int i=0;i<n;++i){
            double a=path[i].z()-truePos[i].z(),b=a+dz[i].z();
            err[0]+=a*a/n;err[1]+=b*b/n;
            Vec t0=tilt[i],t1=t0+dz[i];t1.z()=0.;
            slopes[0]+=t0.squaredNorm()/n;slopes[1]+=t1.squaredNorm()/n;
            // Uniform disk of radius four metres around the scanner.
            slopes[2]+=(a*a+4.*t0.squaredNorm())/n;slopes[3]+=(b*b+4.*t1.squaredNorm())/n;
            if(i>=cycle){
                int j=i-cycle;
                double v=a-(path[j].z()-truePos[j].z());
                double w=v+dz[i].z()-dz[j].z();
                Vec p=t0-tilt[j],q=t1-tilt[j]-dz[j];q.z()=0.;
                slopes[4]+=(v*v+4.*p.squaredNorm())/cycle;
                slopes[5]+=(w*w+4.*q.squaredNorm())/cycle;
                err[2]+=v*v/cycle;err[3]+=w*w/cycle;
            }
        }
        std::cout<<std::setprecision(9)<<16*rep+kind<<","<<kind<<","<<n<<","<<done<<","<<links.size()<<","<<res.held;
        for(double e:err)std::cout<<","<<std::sqrt(e);
        std::cout<<","<<res.peak<<","<<res.jump;
        for(double e:slopes)std::cout<<","<<std::sqrt(e);
        std::cout<<std::endl;
    }
    return 0;
}
