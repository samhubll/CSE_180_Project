// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// OFFLINE: production perception functions, no ROS initialization or publication.
#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>
#include <iterator>
#include <stdexcept>
#include <nlohmann/json.hpp>
#include "search/perception.hpp"
using Json=nlohmann::json;
namespace P=search_perception;

sensor_msgs::msg::Image image(const Json & j) {
  sensor_msgs::msg::Image d;
  d.header.frame_id=j.at("frame"); d.width=j.at("width");d.height=j.at("height");
  d.encoding=j.at("encoding");d.step=j.at("step");d.is_bigendian=j.at("endian");
  const int64_t ns=j.at("source_ns");d.header.stamp.sec=ns/1000000000;d.header.stamp.nanosec=ns%1000000000;
  std::ifstream file(j.at("file").get<std::string>(),std::ios::binary);
  if(!file)throw std::runtime_error("missing saved real depth payload");
  d.data.assign(std::istreambuf_iterator<char>(file),{});return d;
}
vision_msgs::msg::BoundingBox2D box(const Json & j) {
  vision_msgs::msg::BoundingBox2D b;b.center.position.x=j.at("center_x");b.center.position.y=j.at("center_y");
  b.center.theta=j.at("theta");b.size_x=j.at("size_x");b.size_y=j.at("size_y");return b;
}
Json sample(const sensor_msgs::msg::Image & d,const vision_msgs::msg::BoundingBox2D & b) {
  std::string reason;P::DepthOptions options; options.max_depth_m=10.0; auto e=P::sample_depth(d,b,options,&reason);
  if(!e)return {{"offline_depth_usable",false},{"reason",reason}};
  return {{"offline_depth_usable",true},{"median_depth_m",e->depth_m},{"u",e->u},{"v",e->v},
    {"valid_pixels",e->valid_pixels},{"total_pixels",e->total_pixels},
    {"valid_fraction",double(e->valid_pixels)/e->total_pixels}};
}
int self_test() {
  int checks=0;auto check=[&](bool v){++checks;if(!v)throw std::runtime_error("offline ROI check "+std::to_string(checks));};
  sensor_msgs::msg::Image d;d.header.frame_id="optical";d.width=10;d.height=10;d.encoding="32FC1";d.step=40;d.data.resize(400);
  float f=2;for(size_t i=0;i<100;++i)std::memcpy(d.data.data()+4*i,&f,4);
  vision_msgs::msg::BoundingBox2D b;b.center.position.x=4.5;b.center.position.y=4.5;b.size_x=10;b.size_y=10;
  auto a=sample(d,b);check(a["offline_depth_usable"]==true);check(a["valid_pixels"]==25);check(a["median_depth_m"]==2);
  b.size_x=b.size_y=6;check(sample(d,b)["offline_depth_usable"]==false);
  b.size_x=b.size_y=10;b.center.position.x=-30;check(sample(d,b)["offline_depth_usable"]==false);
  b.center.position.x=4.5;b.center.theta=.1;check(sample(d,b)["offline_depth_usable"]==false);b.center.theta=0;
  f=std::numeric_limits<float>::infinity();for(size_t i=0;i<100;++i)std::memcpy(d.data.data()+4*i,&f,4);
  check(sample(d,b)["offline_depth_usable"]==false);
  f=0;for(size_t i=0;i<100;++i)std::memcpy(d.data.data()+4*i,&f,4);check(sample(d,b)["offline_depth_usable"]==false);
  f=2;for(size_t i=0;i<100;++i)std::memcpy(d.data.data()+4*i,&f,4);
  d.data.pop_back();check(sample(d,b)["offline_depth_usable"]==false);
  d.data.push_back(0);d.encoding="wrong";check(sample(d,b)["offline_depth_usable"]==false);
  d.encoding="32FC1";sensor_msgs::msg::CameraInfo c;c.header.frame_id="wrong";c.width=10;c.height=10;c.k={10,0,5,0,10,5,0,0,1};
  P::DepthOptions options; options.max_depth_m=10.0; auto e=P::sample_depth(d,b,options);std::string why;check(!P::project(*e,c,d,&why));
  c.header.frame_id="optical";c.distortion_model="plumb_bob";c.d={0,0,0,0,0};c.r={1,0,0,0,1,0,0,0,1};c.p={10,0,5,0,0,10,5,0,0,0,1,0};
  auto p=P::project(*e,c,d,&why);check(bool(p));check(std::isfinite(p->x)&&p->z==2);
  std::cout<<Json({{"offline_checks",checks},{"pass",true},{"live_evidence",false}}).dump()<<'\n';return 0;
}
int main(int argc,char **argv) {
 try {
  if(argc==2&&std::string(argv[1])=="--self-test")return self_test();
  if(argc!=2)throw std::runtime_error("Usage roi_replay REQUESTS.json (offline only)");
  std::ifstream f(argv[1]);Json req;f>>req;Json out=Json::array();
  for(const auto & row:req) {
   auto d=image(row.at("depth"));auto b=box(row.at("box"));auto r=sample(d,b);r["source_ns"]=row.at("source_ns");r["box_index"]=row.at("box_index");
   if(r["offline_depth_usable"]==true) {
    sensor_msgs::msg::CameraInfo c;auto cj=row.at("camera");c.header.frame_id=cj.at("frame");c.width=cj.at("width");c.height=cj.at("height");
    c.distortion_model=cj.at("distortion_model");c.d=cj.at("d").get<std::vector<double>>();
    c.k=cj.at("k").get<std::array<double,9>>();c.r=cj.at("r").get<std::array<double,9>>();c.p=cj.at("p").get<std::array<double,12>>();
    c.binning_x=cj.at("binning_x");c.binning_y=cj.at("binning_y");const auto roi=cj.at("roi");
    c.roi.x_offset=roi.at("x_offset");c.roi.y_offset=roi.at("y_offset");c.roi.width=roi.at("width");c.roi.height=roi.at("height");c.roi.do_rectify=roi.at("do_rectify");
    P::DepthOptions options; options.max_depth_m=10.0; auto e=P::sample_depth(d,b,options);std::string why;auto p=P::project(*e,c,d,&why);
    r["offline_projection_usable"]=bool(p);
    if(p)r["optical_point_xyz_m"]={p->x,p->y,p->z};else r["projection_rejection"]=why;
   }
   out.push_back(r);
  }
  std::cout<<out.dump(2)<<'\n';return 0;
 }catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 2;}
}
