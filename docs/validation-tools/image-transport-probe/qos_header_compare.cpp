// Validation-only serialized HEADER comparison. No image deserialization/pixel
// copies, Nav2, pose, detection, motion or image publishers.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <set>
#include <string>
#include <thread>
#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "nlohmann/json.hpp"
using J=nlohmann::json;using Clock=std::chrono::steady_clock;
volatile std::sig_atomic_t stopped=0;
void signal_stop(int s){stopped=s;}
struct Header {int64_t ns;std::string frame;};
Header header(const uint8_t *p,size_t n){
 if(n<16||p[0]!=0||(p[1]!=0&&p[1]!=1))throw std::runtime_error("encapsulation");
 bool le=p[1]==1;auto u=[&](size_t at){if(at+4>n)throw std::runtime_error("short header");uint32_t v=0;for(int i=0;i<4;++i)v|=uint32_t(p[at+i])<<(8*(le?i:3-i));return v;};
 int32_t sec=static_cast<int32_t>(u(4));auto ns=u(8),len=u(12);
 if(sec<0||ns>=1000000000U||len<1||len>257||16+len>n||p[15+len]!=0)throw std::runtime_error("invalid stamp/frame");
 if(sec==0&&ns==0)throw std::runtime_error("zero source");
 return {int64_t(sec)*1000000000LL+ns,std::string(reinterpret_cast<const char*>(p+16),len-1)};
}
J qos(const rclcpp::QoS &v){auto p=v.get_rmw_qos_profile();return {{"reliability",p.reliability==RMW_QOS_POLICY_RELIABILITY_RELIABLE?"reliable":p.reliability==RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT?"best_effort":"unknown"},{"durability",p.durability==RMW_QOS_POLICY_DURABILITY_VOLATILE?"volatile":"other"},{"history",p.history==RMW_QOS_POLICY_HISTORY_KEEP_LAST?"keep_last":"other"},{"depth",p.depth}};}
J numbers(std::vector<double> x){if(x.empty())return {{"count",0}};std::sort(x.begin(),x.end());return {{"count",x.size()},{"minimum",x.front()},{"median",x[(x.size()-1)/2]},{"p95",x[static_cast<size_t>(.95*(x.size()-1))]},{"maximum",x.back()}};}
struct Stream {std::string topic,name;std::set<int64_t> sources;std::vector<double> ages;size_t callbacks=0,invalid=0,wrong_frame=0,clock_unavailable=0,duplicates=0,reordered=0,overflow=0,max_bytes=0;int64_t previous=0;double first_wall=-1,last_wall=-1;rclcpp::GenericSubscription::SharedPtr sub;};
class Probe:public rclcpp::Node{
 public:Probe():Node("warehouse_qos_header_compare",rclcpp::NodeOptions().enable_rosout(false).start_parameter_services(false).start_parameter_event_publisher(false)),began_(Clock::now()){
  bool ack=declare_parameter<bool>("acknowledge_validation",false);cid_=declare_parameter<std::string>("source_identity","");path_=declare_parameter<std::string>("output_path","");duration_=declare_parameter<double>("duration_wall_sec",30.0);
  if(!ack||!get_parameter("use_sim_time").as_bool()||cid_.size()!=64||cid_.find_first_not_of("0123456789abcdef")!=std::string::npos||path_.empty()||!std::filesystem::path(path_).is_absolute()||std::filesystem::exists(path_)||std::filesystem::exists(path_+".tmp")||!std::isfinite(duration_)||duration_<3||duration_>60)throw std::runtime_error("Require ACK/simtime/64hex context/new absolute output/duration3..60wall");
  for(const auto &topic:std::array<std::string,2>{"/rgbd_camera/depth_image","/rgbd_camera/image"}){
   for(const auto &profile:std::array<std::pair<std::string,size_t>,4>{{{"BE5",5},{"BE50",50},{"R5",5},{"R50",50}}}){
    auto stream=std::make_shared<Stream>();stream->topic=topic;stream->name=profile.first;streams_.push_back(stream);
    auto q=rclcpp::QoS(profile.second).durability_volatile();if(profile.first[0]=='R')q.reliable();else q.best_effort();
    stream->sub=create_generic_subscription(topic,"sensor_msgs/msg/Image",q,[this,stream](std::shared_ptr<rclcpp::SerializedMessage> wire){
     ++stream->callbacks;const auto &w=wire->get_rcl_serialized_message();stream->max_bytes=std::max(stream->max_bytes,w.buffer_length);
     try{auto h=header(w.buffer,w.buffer_length);if(h.frame!="oakd_rgb_camera_optical_frame"){++stream->wrong_frame;return;}
      if(stream->sources.size()>=20000){++stream->overflow;return;}
      if(!stream->sources.insert(h.ns).second)++stream->duplicates;
      if(stream->previous>h.ns){++stream->reordered;}stream->previous=h.ns;
      const auto t=wall();if(stream->first_wall<0)stream->first_wall=t;stream->last_wall=t;
      const auto current=now().nanoseconds();if(current>0)stream->ages.push_back((current-h.ns)*1e-9);else ++stream->clock_unavailable;
     }catch(const std::exception &){++stream->invalid;}
    });
   }
  }
 }
 double wall()const{return std::chrono::duration<double>(Clock::now()-began_).count();}
 double duration()const{return duration_;}
 int finish(){J rows=J::array(),topics=J::object();for(auto s:streams_){
   double gap=0;int64_t prev=0;for(auto t:s->sources){if(prev)gap=std::max(gap,(t-prev)*1e-9);prev=t;}
   auto first=s->sources.empty()?0:*s->sources.begin(),last=s->sources.empty()?0:*s->sources.rbegin();
   rows.push_back({{"topic",s->topic},{"profile",s->name},{"actual_subscription_qos",qos(s->sub->get_actual_qos())},{"matched_publisher_count",s->sub->get_publisher_count()},{"callbacks",s->callbacks},{"distinct_sources",s->sources.size()},{"first_source_ns",first},{"last_source_ns",last},{"source_span_sim_sec",(last-first)*1e-9},{"maximum_forward_header_gap_sim_sec",gap},{"source_span_rate_hz",last>first?double(s->sources.size()-1)/((last-first)*1e-9):0},{"wall_rate_hz",double(s->sources.size())/wall()},{"first_callback_wall_sec",s->first_wall},{"last_callback_wall_sec",s->last_wall},{"arrival_age_sim_sec",numbers(s->ages)},{"source_clock_lag_max_sim_sec",s->ages.empty()?J(nullptr):J(*std::max_element(s->ages.begin(),s->ages.end()))},{"invalid_header",s->invalid},{"unexpected_frame",s->wrong_frame},{"clock_unavailable",s->clock_unavailable},{"duplicates",s->duplicates},{"reordered",s->reordered},{"sample_limit_overflow",s->overflow},{"maximum_serialized_bytes",s->max_bytes},{"source_ns",s->sources}});
  }
  for(const auto &topic:std::array<std::string,2>{"/rgbd_camera/depth_image","/rgbd_camera/image"}){
   std::set<int64_t> all;int64_t lower=0,upper=INT64_MAX;bool all_seen=true;
   for(auto s:streams_)if(s->topic==topic){all.insert(s->sources.begin(),s->sources.end());if(s->sources.empty())all_seen=false;else{lower=std::max(lower,*s->sources.begin());upper=std::min(upper,*s->sources.rbegin());}}
   J differences=J::object();for(auto s:streams_)if(s->topic==topic){size_t missing=0,in_window=0;for(auto t:all)if(!s->sources.count(t))++missing;for(auto t:s->sources)if(all_seen&&lower<=t&&t<=upper)++in_window;differences[s->name]={{"missing_relative_to_observed_union",missing},{"common_source_window_distinct",in_window}};}
   J publishers=J::array();for(auto info:get_publishers_info_by_topic(topic))publishers.push_back({{"node",info.node_name()},{"namespace",info.node_namespace()},{"type",info.topic_type()},{"offered_qos",qos(info.qos_profile())}});
   topics[topic]={{"observed_union_distinct",all.size()},{"common_source_window_lower_ns",all_seen?lower:0},{"common_source_window_upper_ns",all_seen?upper:0},{"comparison",differences},{"actual_offered_publishers",publishers}};
  }
  bool complete=wall()>=duration_&&!stopped;J result={{"scope","Read-only serialized header transport comparison; no Search processing/recognition/reliability/fullmission PASS"},{"source_context_identity",cid_},{"collector_source_sha256",QOS_PROBE_SOURCE_SHA},{"use_sim_time",true},{"duration_wall_sec",duration_},{"actual_wall_sec",wall()},{"collection_completed",complete},{"interrupted",bool(stopped)},{"signal",int(stopped)},{"application_image_pixel_copies",0},{"image_deserialization",false},{"subscriptions",rows},{"topics",topics},{"acceptance_PASS_claimed",false},{"limitations",{"Different QoS readers share a lightweight process; this does not reproduce Search executor workload.","Observed header union is not a complete publisher ground-truth count; common-window comparison excludes endpoint startup skew.","Arrival age uses this node's ROS clock at callback, not Search callback or later processing time.","Reliability policy is not a promise of zero loss; no robot motion or navigation is issued."}}};
  std::ofstream f(path_+".tmp");f<<result.dump(2)<<'\n';f.close();if(!f)throw std::runtime_error("Write failed");std::filesystem::rename(path_+".tmp",path_);std::cout<<"Header-only comparison complete="<<complete<<"; "<<path_<<'\n';return complete?0:1;
 }
 private:Clock::time_point began_;std::vector<std::shared_ptr<Stream>> streams_;std::string cid_,path_;double duration_;
};
int selftest(){int checks=0;auto ck=[&](bool v){++checks;if(!v)throw std::runtime_error("selftest");};std::vector<uint8_t>b(20);b[1]=1;b[4]=1;b[8]=2;b[12]=4;b[16]='a';b[17]='b';b[18]='c';auto h=header(b.data(),b.size());ck(h.ns==1000000002LL);ck(h.frame=="abc");auto bad=[&](std::vector<uint8_t>x){try{header(x.data(),x.size());return false;}catch(...){return true;}};auto x=b;x[1]=2;ck(bad(x));x=b;x.resize(15);ck(bad(x));x=b;x[12]=0;ck(bad(x));x=b;x[19]=1;ck(bad(x));x=b;x[4]=0;x[8]=0;ck(bad(x));x=b;x[8]=0xff;x[9]=0xff;x[10]=0xff;x[11]=0xff;ck(bad(x));ck(qos(rclcpp::SensorDataQoS())["depth"]==5);ck(qos(rclcpp::QoS(50).reliable())["reliability"]=="reliable");ck(numbers({3.,1.,2.})["median"]==2.);std::cout<<J({{"ROS_initialized",false},{"checks",checks},{"pass",true}}).dump()<<'\n';return 0;}
int main(int argc,char**argv){try{if(argc==2&&std::string(argv[1])=="--self-test")return selftest();if(argc==2&&std::string(argv[1])=="--capabilities"){std::cout<<J({{"ROS_initialized",false},{"source_sha256",QOS_PROBE_SOURCE_SHA},{"serialized_header_only",true},{"application_pixel_copies",0},{"topics",{"/rgbd_camera/depth_image","/rgbd_camera/image"}},{"profiles",{"BE5","BE50","R5","R50"}}}).dump()<<'\n';return 0;}rclcpp::init(argc,argv);std::signal(SIGINT,signal_stop);std::signal(SIGTERM,signal_stop);auto n=std::make_shared<Probe>();rclcpp::executors::SingleThreadedExecutor e;e.add_node(n);while(rclcpp::ok()&&!stopped&&n->wall()<n->duration()){e.spin_some(std::chrono::milliseconds(5));std::this_thread::sleep_for(std::chrono::milliseconds(1));}int rc=n->finish();e.remove_node(n);n.reset();rclcpp::shutdown();return rc;}catch(const std::exception&x){std::cerr<<x.what()<<'\n';return 2;}}
