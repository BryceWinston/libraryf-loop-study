// Local read only. Extract x/y/z in sensor units for independent checks.
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <cmath>
#include <cstdio>
int main(int argc,char**argv){
    if(argc!=2)return 2;
    pcl::PointCloud<pcl::PointXYZ> cloud;
    if(pcl::io::loadPCDFile<pcl::PointXYZ>(argv[1],cloud)||cloud.empty())return 3;
    for(const auto&p:cloud){
        if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z))return 4;
        const float xyz[]={p.x,p.y,p.z};
        if(std::fwrite(xyz,sizeof(float),3,stdout)!=3)return 5;
    }
    return std::fflush(stdout)!=0;
}
