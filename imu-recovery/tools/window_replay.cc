// Offline M20 evaluation only. Invokes the unmodified mapper and publisher-provided
// bag reader. A list controls only which incoming callbacks are supplied.
// No coordinate, map, scan content, measurement timestamp or result is edited.
#include <array>
#include <fstream>
#include <memory>
#include <string>
#include <vector>
#include <cmath>
#include <gflags/gflags.h>
#include <glog/logging.h>
#include <tbb/global_control.h>
#include "core/system/slam.h"
#include "wrapper/bag_io.h"
#include "io/yaml_io.h"
#include "utils/console.h"

DEFINE_string(config,"config/m20_pro.yaml","M20 configuration");
DEFINE_string(input_bag,"","Unchanged SQLite bag");
DEFINE_string(map_path,"","New output folder");
DEFINE_string(windows,"","Whitespace-separated channel (0 points, 1 IMU), start and end in seconds");
namespace {
struct Mask {
    std::array<std::vector<std::pair<double,double>>,2> windows;
    std::array<size_t,2> input{},skip{};
    std::int64_t origin=0,prior=0;
    explicit Mask(const std::string& source){
        std::ifstream file(source);
        if(!file)throw std::runtime_error("cannot read schedule");
        int k=0;double a=0.,b=0.;
        for(;;){
            file>>std::ws;
            if(file.eof())break;
            if(!(file>>k>>a>>b)||k<0||k>1||!(b>a&&a>=0.&&b<7200.))
                throw std::runtime_error("invalid time range");
            windows[k].emplace_back(a,b);
            if(windows[k].size()>2048)throw std::runtime_error("time list too long");
        }
    }
    bool keep(int k,std::int64_t n){
        if(n<prior||n<=0)throw std::runtime_error("invalid recorded order");
        if(!origin)origin=n;
        prior=n;
        const double elapsed=double(n-origin)*1.e-9;
        ++input[k];
        for(const auto& block:windows[k])if(block.first<=elapsed&&elapsed<block.second){
            ++skip[k];return false;
        }
        return true;
    }
};
}
int main(int argc,char**argv){
    google::InitGoogleLogging(argv[0]);
    FLAGS_stderrthreshold=google::INFO;
    google::ParseCommandLineFlags(&argc,&argv,true);
    try{
        auto log=std::make_unique<lightning::console::Session>("Mapping",false);
        if(FLAGS_input_bag.empty()||FLAGS_map_path.empty()||FLAGS_windows.empty())return 2;
        tbb::global_control limit(tbb::global_control::max_allowed_parallelism,4);
        lightning::YAML_IO yaml(FLAGS_config);
        lightning::SlamSystem::Options options;
        options.online_mode_=false;
        lightning::SlamSystem mapper(options);
        if(!mapper.Init(FLAGS_config))return 3;
        mapper.StartSLAM("new_map");
        lightning::RosbagIO bag(FLAGS_input_bag);
        Mask mask(FLAGS_windows);
        rclcpp::Serialization<sensor_msgs::msg::Imu> imu;
        rclcpp::Serialization<sensor_msgs::msg::PointCloud2> cloud;
        bag.AddHandle(yaml.GetValue<std::string>("common","imu_topic"),[&](const lightning::RosbagIO::MsgType& record){
            if(!mask.keep(1,record->time_stamp))return true;
            sensor_msgs::msg::Imu msg;
            rclcpp::SerializedMessage bytes(*record->serialized_data);
            imu.deserialize_message(&bytes,&msg);
            auto x=std::make_shared<lightning::IMU>();
            x->timestamp=lightning::ToSec(msg.header.stamp);
            x->ReadAttitude(msg);
            x->linear_acceleration=lightning::Vec3d(msg.linear_acceleration.x,msg.linear_acceleration.y,msg.linear_acceleration.z);
            x->angular_velocity=lightning::Vec3d(msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z);
            mapper.ProcessIMU(x);
            return true;
        });
        bag.AddHandle(yaml.GetValue<std::string>("common","lidar_topic"),[&](const lightning::RosbagIO::MsgType& record){
            if(!mask.keep(0,record->time_stamp))return true;
            auto x=std::make_shared<sensor_msgs::msg::PointCloud2>();
            rclcpp::SerializedMessage bytes(*record->serialized_data);
            cloud.deserialize_message(&bytes,x.get());
            mapper.ProcessLidar(x);
            return true;
        });
        bag.Go();
        LOG(INFO)<<"replay total "<<mask.input[0]<<" "<<mask.input[1]<<" omitted "<<mask.skip[0]<<" "<<mask.skip[1];
        if(!mapper.SaveMap(FLAGS_map_path))return 4;
        if(!mapper.FinishRecording())return 5;
        return 0;
    }catch(const std::exception& ex){
        LOG(ERROR)<<ex.what();
        return 6;
    }
}
