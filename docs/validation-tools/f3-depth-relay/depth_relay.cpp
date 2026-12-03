// Copyright 2026 CSE180 student. SPDX-License-Identifier: Apache-2.0
// Validation-only transparent DEPTH relay. It never creates images or motion.
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <nlohmann/json.hpp>
#include <openssl/sha.h>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
using Json=nlohmann::json;using Clock=std::chrono::steady_clock;
std::string sha(const uint8_t *p,size_t n){unsigned char d[SHA256_DIGEST_LENGTH];SHA256(p,n,d);std::ostringstream s;for(auto b:d)s<<std::hex<<std::setw(2)<<std::setfill('0')<<int(b);return s.str();}
bool identity(const std::string&s){return s.size()==64&&s.find_first_not_of("0123456789abcdef")==std::string::npos;}
bool valid_header(const sensor_msgs::msg::Image&i){return i.header.stamp.sec>=0&&i.header.stamp.nanosec<1000000000u&&(i.header.stamp.sec>0||i.header.stamp.nanosec>0)&&i.header.frame_id=="oakd_rgb_camera_optical_frame"&&i.width==320&&i.height==240&&i.encoding=="32FC1"&&i.step>=1280&&i.data.size()==size_t(i.step)*i.height;}
class Relay:public rclcpp::Node{
 public:Relay():Node("fault_depth_only_relay"),began_(Clock::now()){
  auto ack=declare_parameter<bool>("acknowledge_validation",false);cid_=declare_parameter<std::string>("source_identity","");out_=declare_parameter<std::string>("output_directory","");duration_=declare_parameter<double>("duration_wall_sec",3600);
  if(!ack||!get_parameter("use_sim_time").as_bool()||!identity(cid_)||out_.empty()||out_[0]!='/'||std::filesystem::exists(out_)||duration_<3||duration_>3600||!std::isfinite(duration_))throw std::runtime_error("Require ACK, sim time, source CID, NEW absolute directory and duration3..3600");
  std::filesystem::create_directory(out_);rows_.open(out_+"/forwarded.jsonl");if(!rows_)throw std::runtime_error("Cannot create relay log");
  auto qos=rclcpp::SensorDataQoS();pub_=create_generic_publisher("/validation/f3/depth_image","sensor_msgs/msg/Image",qos);
  sub_=create_generic_subscription("/rgbd_camera/depth_image","sensor_msgs/msg/Image",qos,[this](std::shared_ptr<rclcpp::SerializedMessage> wire){
   const auto &raw=wire->get_rcl_serialized_message();std::string hash=sha(raw.buffer,raw.buffer_length);sensor_msgs::msg::Image image;bool decoded=true;
   try{rclcpp::Serialization<sensor_msgs::msg::Image> serializer;serializer.deserialize_message(wire.get(),&image);}catch(...){decoded=false;}
   // Publish the ORIGINAL serialized payload, including original stamp/frame/data.
   pub_->publish(*wire);++count_;int64_t stamp=decoded?(int64_t(image.header.stamp.sec)*1000000000LL+image.header.stamp.nanosec):0;
   if(first_==0&&stamp>0)first_=stamp;last_=stamp;
   bool valid=decoded&&valid_header(image);if(valid)++valid_;else ++invalid_;
   if(count_<=100000){Json row={{"source_ns",stamp},{"arrival_clock_ns",now().nanoseconds()},{"serialized_bytes",raw.buffer_length},{"input_sha256",hash},{"published_same_serialized_buffer",true},{"frame",decoded?image.header.frame_id:"decode_failed"},{"valid_observed_depth_layout",valid}};rows_<<row.dump()<<'\n';if(count_%10==0)rows_.flush();}else overflow_=true;
   if(!armed_&&valid_>=3&&now().nanoseconds()>0){armed_=true;rows_.flush();RCLCPP_INFO(get_logger(),"Depth-only relay armed: 3 real source images forwarded unchanged");}
  });
 }
 bool tick(){return std::chrono::duration<double>(Clock::now()-began_).count()<duration_;}
 void finish(){rows_.flush();rows_.close();Json j={{"schema_version",1},{"scope","validation-only depth passthrough, no point/detection/motion publisher"},{"source_identity",cid_},{"use_sim_time",true},{"input","/rgbd_camera/depth_image"},{"output","/validation/f3/depth_image"},{"forwarded",count_},{"valid_observed_layout",valid_},{"invalid_observed_layout",invalid_},{"first_source_ns",first_},{"last_source_ns",last_},{"armed",armed_},{"row_log_limit_exceeded",overflow_},{"source_headers_or_payload_rewritten",false},{"acceptance_PASS_claimed",false}};std::ofstream(out_+"/manifest.json")<<j.dump(2)<<'\n';}
 private:Clock::time_point began_;std::string cid_,out_;double duration_;std::ofstream rows_;size_t count_=0,valid_=0,invalid_=0;int64_t first_=0,last_=0;bool armed_=false,overflow_=false;rclcpp::GenericPublisher::SharedPtr pub_;rclcpp::GenericSubscription::SharedPtr sub_;
};
int main(int argc,char**argv){if(argc==2&&std::string(argv[1])=="--self-test"){
 int n=0;auto ck=[&](bool v){if(!v)throw std::runtime_error("offlinecheck");++n;};ck(identity(std::string(64,'a')));ck(!identity(std::string(64,'G')));ck(!identity("a"));const uint8_t abc[]={97,98,99};ck(sha(abc,3)=="ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");sensor_msgs::msg::Image im;im.header.stamp.sec=1;im.header.frame_id="oakd_rgb_camera_optical_frame";im.width=320;im.height=240;im.encoding="32FC1";im.step=1280;im.data.resize(307200);ck(valid_header(im));im.header.stamp.sec=0;ck(!valid_header(im));im.header.stamp.sec=1;im.encoding="16UC1";ck(!valid_header(im));im.encoding="32FC1";im.data.pop_back();ck(!valid_header(im));std::cout<<Json{{"offline_checks",n},{"ROS_initialized",false}}.dump()<<'\n';return 0;}
 rclcpp::init(argc,argv);try{auto n=std::make_shared<Relay>();while(rclcpp::ok()&&n->tick()){rclcpp::spin_some(n);std::this_thread::sleep_for(std::chrono::milliseconds(5));}n->finish();rclcpp::shutdown();return 0;}catch(const std::exception&e){std::cerr<<e.what()<<'\n';rclcpp::shutdown();return 2;}}
