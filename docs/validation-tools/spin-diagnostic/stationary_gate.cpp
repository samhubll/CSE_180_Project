// Private read-only diagnostic guard: no goals, commands, pose resets or truth.
#include <chrono>
#include <cmath>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "action_msgs/msg/goal_status_array.hpp"
#include "std_srvs/srv/empty.hpp"
#include "nlohmann/json.hpp"
#include "future_odom.hpp"
using Json=nlohmann::json;
using Steady=std::chrono::steady_clock;
static volatile std::sig_atomic_t stopped=0;
static void stop(int n){stopped=n;}
static int64_t ns(const builtin_interfaces::msg::Time&s){return s.sec>=0&&s.nanosec<1000000000U?int64_t(s.sec)*1000000000LL+s.nanosec:0;}
class Gate:public rclcpp::Node{
public:
 Gate():Node("private_stationary_sensor_gate",rclcpp::NodeOptions().enable_rosout(false).start_parameter_services(false).start_parameter_event_publisher(false)),start(Steady::now()){
  if(!get_parameter("use_sim_time").as_bool())throw std::runtime_error("use_sim_time required");
  output=declare_parameter<std::string>("output_path","");cid=declare_parameter<std::string>("source_identity","");
  requests=declare_parameter<int>("nomotion_requests",0);
  minimum=declare_parameter<double>("minimum_stopped_sim_sec",3);limit=declare_parameter<double>("wall_timeout_sec",30);
  if((requests!=0&&requests!=2)||output.empty()||std::filesystem::exists(output)||std::filesystem::exists(output+".tmp")||cid.size()!=64||minimum<3||minimum>10||limit<15||limit>45)throw std::runtime_error("Invalid new output/context/bounds");
  const auto qos=rclcpp::SensorDataQoS().keep_last(100);
  odom=create_subscription<nav_msgs::msg::Odometry>("/odom",qos,[this](const nav_msgs::msg::Odometry&m){
   auto t=ns(m.header.stamp);double v=std::hypot(m.twist.twist.linear.x,m.twist.twist.linear.y),w=std::abs(m.twist.twist.angular.z);auto now=this->now().nanoseconds();
   bool finite=std::isfinite(v)&&std::isfinite(w)&&std::isfinite(m.twist.twist.linear.z)&&std::isfinite(m.twist.twist.angular.x)&&std::isfinite(m.twist.twist.angular.y);
   bool valid=t>0&&finite&&m.header.frame_id=="odom"&&(m.child_frame_id=="base_link"||m.child_frame_id=="base_footprint")&&odom_stamp_disposition(t,now)!=OdomStampDisposition::invalid;
   ++odom_count;if(!valid){++invalid;zero_start=zero_end=0;return;}if(odom_stamp_disposition(t,now)==OdomStampDisposition::future){++future_odom_skipped;return;}times["odom"]=t;last_v=v;last_w=w;
   if(t<=zero_end)return;
   if(v>.01||w>.02){++moving;zero_start=zero_end=0;return;}
   if(zero_end>0&&t-zero_end>300000000LL){++gaps;zero_start=0;}
   if(!zero_start)zero_start=t;zero_end=t;++zero_count;
  });
  scan=create_subscription<sensor_msgs::msg::LaserScan>("/scan",qos,[this](const sensor_msgs::msg::LaserScan&m){if(!m.ranges.empty()&&m.range_max>0)times["scan"]=ns(m.header.stamp);});
  rgb=create_subscription<sensor_msgs::msg::Image>("/rgbd_camera/image",rclcpp::QoS(50).reliable().durability_volatile(),[this](const sensor_msgs::msg::Image&m){if(m.width==320&&m.height==240&&m.encoding=="rgb8"&&m.step==960&&m.data.size()==230400)times["rgb"]=ns(m.header.stamp);});
  depth=create_subscription<sensor_msgs::msg::Image>("/rgbd_camera/depth_image",rclcpp::QoS(50).reliable().durability_volatile(),[this](const sensor_msgs::msg::Image&m){if(m.width==320&&m.height==240&&m.encoding=="32FC1"&&m.step==1280&&m.data.size()==307200)times["depth"]=ns(m.header.stamp);});
  info=create_subscription<sensor_msgs::msg::CameraInfo>("/rgbd_camera/camera_info",rclcpp::QoS(50).reliable().durability_volatile(),[this](const sensor_msgs::msg::CameraInfo&m){if(m.width==320&&m.height==240&&std::isfinite(m.k[0])&&m.k[0]>0&&std::isfinite(m.k[4])&&m.k[4]>0)times["camera_info"]=ns(m.header.stamp);});
  cost=create_subscription<nav2_msgs::msg::Costmap>("/local_costmap/costmap_raw",rclcpp::QoS(10).reliable().transient_local(),[this](const nav2_msgs::msg::Costmap&m){if(m.header.frame_id=="odom"&&m.metadata.resolution>0&&m.metadata.size_x>0&&m.metadata.size_y>0&&m.data.size()==size_t(m.metadata.size_x)*m.metadata.size_y)times["local_costmap"]=ns(m.header.stamp);});
  auto statuses=[this](const std::string&channel,const action_msgs::msg::GoalStatusArray&m){bool active=false;for(const auto&r:m.status_list){if(r.status>=1&&r.status<=3)active=true;}actions[channel]=active;};
  spin=create_subscription<action_msgs::msg::GoalStatusArray>("/spin/_action/status",rclcpp::QoS(10).reliable().transient_local(),[statuses](const action_msgs::msg::GoalStatusArray&m){statuses("spin",m);});
  nav=create_subscription<action_msgs::msg::GoalStatusArray>("/navigate_to_pose/_action/status",rclcpp::QoS(10).reliable().transient_local(),[statuses](const action_msgs::msg::GoalStatusArray&m){statuses("navigate",m);});
 }
 bool tick(){
  int64_t t=now().nanoseconds();if(t>last_clock){++clock_progress;if(!first_clock)first_clock=t;clock_update=Steady::now();}if(last_clock>0&&t<last_clock){rewind=true;}last_clock=t;
  bool fresh=true;for(const auto&name:{"odom","scan","rgb","depth","camera_info","local_costmap"}){auto s=times[name];auto age=t-s;double maxage=std::string(name)=="local_costmap"?1.:.5;if(s<=0||age<-100000000LL||age>int64_t(maxage*1e9))fresh=false;}
  bool active=false;for(const auto&p:actions)active|=p.second;
  double span=zero_start>0?(zero_end-zero_start)*1e-9:0.;
  pass=first_clock>0&&clock_progress>2&&!rewind&&fresh&&!active&&span>=minimum&&zero_end<=t&&t-zero_end<=500000000LL;
  if(pass)return false;
  if(rewind||(first_clock&&std::chrono::duration<double>(Steady::now()-clock_update).count()>3.0)||wall()>limit)return false;
  return true;
 }
 void nomotion(rclcpp::executors::SingleThreadedExecutor &e){
  if(!pass||requests==0)return;
  auto client=create_client<std_srvs::srv::Empty>("/request_nomotion_update");
  for(int i=0;i<requests;++i){
   const auto began=Steady::now();
   while(!client->service_is_ready()&&!stopped&&std::chrono::duration<double>(Steady::now()-began).count()<2.){e.spin_some();tick();if(!pass)return;std::this_thread::sleep_for(std::chrono::milliseconds(5));}
   tick();if(!pass||stopped||!client->service_is_ready()){pass=false;return;}
   auto sent=now().nanoseconds();auto future=client->async_send_request(std::make_shared<std_srvs::srv::Empty::Request>());const auto deadline=Steady::now()+std::chrono::seconds(2);
   while(!stopped&&Steady::now()<deadline&&future.wait_for(std::chrono::milliseconds(0))!=std::future_status::ready){e.spin_some();tick();if(!pass)return;std::this_thread::sleep_for(std::chrono::milliseconds(5));}
   bool ack=future.wait_for(std::chrono::milliseconds(0))==std::future_status::ready;
   acknowledgements.push_back({{"request",i+1},{"sent_sim_ns",sent},{"ack_sim_ns",now().nanoseconds()},{"acknowledged",ack},{"stopped_odom_proved_before_request",true}});
   if(!ack){client->remove_pending_request(future);pass=false;return;}
   int64_t after=now().nanoseconds();auto tail=Steady::now()+std::chrono::seconds(4);
   while(!stopped&&now().nanoseconds()-after<1000000000LL&&Steady::now()<tail){e.spin_some();tick();if(!pass)return;std::this_thread::sleep_for(std::chrono::milliseconds(5));}
   if(stopped||now().nanoseconds()-after<1000000000LL){pass=false;return;}
  }
 }
 double wall()const{return std::chrono::duration<double>(Steady::now()-start).count();}
 int finish(){
  Json ages=Json::object();for(const auto&p:times)ages[p.first]=(last_clock-p.second)*1e-9;
  Json j={{"scope","Read-only actual odometry stop and sensor freshness gate; no localization accuracy or no-motion ACK stop inference"},{"source_identity",cid},{"use_sim_time",true},{"truth_input",false},{"motion_goals_sent",0},{"pass",pass&&stopped==0},{"interruption_signal",int(stopped)},{"nomotion_requests_requested",requests},{"nomotion_acknowledgements",acknowledgements},{"ack_is_not_stop_proof",true},{"minimum_stopped_sim_sec",minimum},{"continuous_stopped_sim_sec",zero_start>0?(zero_end-zero_start)*1e-9:0.},{"zero_start_ns",zero_start},{"zero_end_ns",zero_end},{"first_clock_ns",first_clock},{"last_clock_ns",last_clock},{"clock_progressions",clock_progress},{"clock_rewind",rewind},{"source_stamps",times},{"source_age_sim_sec",ages},{"latest_active_actions",actions},{"last_linear_mps",last_v},{"last_angular_rps",last_w},{"maximum_linear_mps",.01},{"maximum_angular_rps",.02},{"maximum_odom_gap_sim_sec",.3},{"odom_samples",odom_count},{"zero_samples",zero_count},{"moving_samples",moving},{"invalid_odom",invalid},{"future_odom_samples_skipped_without_stop_credit",future_odom_skipped},{"odom_gaps",gaps},{"wall_sec",wall()},{"wall_timeout_sec",limit},{"no_publishers",get_node_graph_interface()->get_publisher_names_and_types_by_node(get_name(),get_namespace()).empty()}};
  std::ofstream f(output+".tmp");f<<j.dump(2)<<'\n';f.close();if(!f)throw std::runtime_error("write failed");std::filesystem::rename(output+".tmp",output);return pass&&stopped==0?0:1;
 }
private:
 int requests=0;Json acknowledgements=Json::array();
 std::string output,cid;Steady::time_point start,clock_update=Steady::now();double minimum=3,limit=30,last_v=0,last_w=0;bool pass=false,rewind=false;int64_t first_clock=0,last_clock=0,zero_start=0,zero_end=0;size_t clock_progress=0,odom_count=0,zero_count=0,moving=0,invalid=0,gaps=0,future_odom_skipped=0;std::map<std::string,int64_t>times;std::map<std::string,bool>actions;
 rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom;rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan;rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr rgb,depth;rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info;rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr cost;rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr spin,nav;
};
int main(int argc,char**argv){setenv("FASTDDS_BUILTIN_TRANSPORTS","UDPv4",1);rclcpp::init(argc,argv,rclcpp::InitOptions(),rclcpp::SignalHandlerOptions::None);std::signal(SIGINT,stop);std::signal(SIGTERM,stop);int rc=2;try{auto g=std::make_shared<Gate>();rclcpp::executors::SingleThreadedExecutor e;e.add_node(g);while(rclcpp::ok()&&!stopped&&g->tick()){e.spin_some();std::this_thread::sleep_for(std::chrono::milliseconds(5));}g->nomotion(e);rc=g->finish();}catch(const std::exception&e){std::cerr<<e.what()<<'\n';}rclcpp::shutdown();return rc;}
