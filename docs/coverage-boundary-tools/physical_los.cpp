#include "geometry.hpp"
#include "search/coverage_plan.hpp"
#include <chrono>
namespace sc=search_coverage;
constexpr double eps=1e-9;
struct Block {
  std::string name;
  std::vector<V> p;
  double lx=1e99,hx=-1e99,ly=1e99,hy=-1e99;
};
std::vector<Block> blocks;
void load_scene(const std::string & path){
  load_geometry(path);
  for(auto&p:projected){
    Block b;
    b.name=p.name;
    b.p=p.points;
    for(V v:b.p){
      b.lx=std::min(b.lx,v.x);
      b.hx=std::max(b.hx,v.x);
      b.ly=std::min(b.ly,v.y);
      b.hy=std::max(b.hy,v.y);
    }
    blocks.push_back(b);
  }
}
// Closed-segment intersection includes collinear overlap and endpoint contact.
bool segmeet(V a,V b,V c,V d){
  if(std::max(a.x,b.x)+eps<std::min(c.x,d.x)||std::max(c.x,d.x)+eps<std::min(a.x,b.x)||std::max(a.y,b.y)+eps<std::min(c.y,d.y)||std::max(c.y,d.y)+eps<std::min(a.y,b.y))return false;
  double p=cross2(a,b,c),q=cross2(a,b,d),r=cross2(c,d,a),s=cross2(c,d,b);
  if(((p>0&&q<0)||(p<0&&q>0))&&((r>0&&s<0)||(r<0&&s>0)))return true;
  return std::min({
    segmentdistance(a,c,d),segmentdistance(b,c,d),segmentdistance(c,a,b),segmentdistance(d,a,b)
  })<=eps;
}
bool blocked(V a,V b,std::string*why=nullptr){
  double lx=std::min(a.x,b.x),hx=std::max(a.x,b.x),ly=std::min(a.y,b.y),hy=std::max(a.y,b.y);
  for(auto&poly:blocks){
    if(poly.lx>hx+eps||poly.hx<lx-eps||poly.ly>hy+eps||poly.hy<ly-eps)continue;
    bool hit=false;
    if(poly.p.size()==1)hit=segmentdistance(poly.p[0],a,b)<=eps;
    else{
      for(size_t i=0; i<poly.p.size()&&!hit; i++)hit=segmeet(a,b,poly.p[i],poly.p[(i+1)%poly.p.size()]);
      if(!hit&&poly.p.size()>=3)for(size_t i=1; i+1<poly.p.size()&&!hit; i++)hit=triangledistance(a,poly.p[0],poly.p[i],poly.p[i+1])<=eps||triangledistance(b,poly.p[0],poly.p[i],poly.p[i+1])<=eps;
    }
    if(hit){
      if(why)*why=poly.name;
      return true;
    }
  }
  for(auto&s:solids){
    if(s.type!="cylinder")continue;
    if(s.tf.p.z+s.length/2<0.02||s.tf.p.z-s.length/2>1.8)continue;
    if(std::abs(s.tf.r[2][2]-1)>1e-10)throw std::runtime_error("tilted cylinder");
    if(segmentdistance(s.tf.p,a,b)<=s.radius+eps){
      if(why)*why=s.name;
      return true;
    }
  }
  return false;
}
struct View {
  V base,cam;
  double yaw,clearance;
  int wi,hi,pos,yi;
};
struct Target {
  V p;
  double clear;
  bool internal;
};
std::vector<View> views;
int disagreements=0;
double column_clearance(V p){
  return columndistance(p,!contains({
    p.x,p.y,0.02
  },disagreements).empty()).first;
}
// Camera containment is rejected before the optical and conservative LOS gates.
int classify(const View&v,const Target&t,std::string*why=nullptr){
  if(v.clearance<=eps)return 1;
  double dx=t.p.x-v.cam.x,dy=t.p.y-v.cam.y,radial=std::hypot(dx,dy),depth=dx*std::cos(v.yaw)+dy*std::sin(v.yaw);
  if(radial<sc::kMinimumUsableRangeM)return 2;
  if(radial>sc::kUsableRangeM)return 3;
  if(depth<sc::kMinimumUsableOpticalDepthM||depth<0.3)return 4;
  if(!sc::in_view(std::atan2(dy,dx),v.yaw))return 5;
  if(blocked(v.cam,t.p,why))return 6;
  return 0;
}
int viewidx(int wi,int hi,int pos,int yi){
  return ((wi*8+hi)*9+pos)*3+yi;
}
void selfcheck(){
  if(!segmeet({
    0,0,0
  },{
    2,0,0
  },{
    1,-1,0
  },{
    1,1,0
  })||!segmeet({
    0,0,0
  },{
    1,0,0
  },{
    1,0,0
  },{
    2,0,0
  })||!segmeet({
    0,0,0
  },{
    2,0,0
  },{
    1,0,0
  },{
    3,0,0
  })||segmeet({
    0,0,0
  },{
    1,0,0
  },{
    2,0,0
  },{
    3,0,0
  }))throw std::runtime_error("segment selfcheck");
}
int main(int argc,char **argv){
  if(argc!=4){
    std::cerr<<"usage: physical_los SCENE.json COLUMNS.csv OUTPUT_DIRECTORY\n";
    return 2;
  }
  output_directory=argv[3];
  std::filesystem::create_directories(output_directory);
  selfcheck();
  auto start=std::chrono::steady_clock::now();
  load_scene(argv[1]);
  const auto&route=sc::warehouse_waypoints();
  std::ofstream stops(output_directory + "/physical-waypoint-collisions.csv");
  stops<<"waypoint,x_m,y_m,nominal_base_column_clearance_m,xy_tolerance_m,nominal_base_inside_slab_projection,nominal_heading_cameras_inside_slab_projection,all_probe_cameras_inside_slab_projection\n"<<std::setprecision(17);
  int basecollisions=0,nominalcamcollisions=0,probecamcollisions=0;
  double minbaseclear=1e99;
  for(size_t wi=0; wi<route.size(); wi++){
    auto w=route[wi];
    double bc=column_clearance({
      w.x,w.y,0
    });
    basecollisions+=bc<=eps;
    minbaseclear=std::min(minbaseclear,bc);
    int nominalbad=0,probebad=0;
    for(int hi=0; hi<8; hi++)for(int pos=0; pos<9; pos++)for(int yi=0; yi<3; yi++){
      double px=w.x,py=w.y;
      if(pos){
        double a=(pos-1)*sc::kPi/4;
        px+=w.position_tolerance_m*std::cos(a);
        py+=w.position_tolerance_m*std::sin(a);
      }
      double yaw=w.yaw+sc::kScanOffsetsRad[hi]+(yi-1)*sc::kMaximumHeadingErrorRad;
      V cam{
        px-0.0596*std::cos(yaw),py-0.0596*std::sin(yaw),0
      };
      double cc=column_clearance(cam);
      probebad+=cc<=eps;
      if(pos==0&&yi==1)nominalbad+=cc<=eps;
      views.push_back({
        {
          px,py,0
        },cam,yaw,cc,static_cast<int>(wi),hi,pos,yi
      });
    }
    stops<<wi+1<<','<<w.x<<','<<w.y<<','<<bc<<','<<w.position_tolerance_m<<','<<(bc<=eps)<<','<<nominalbad<<','<<probebad<<'\n';
    nominalcamcollisions+=nominalbad;
    probecamcollisions+=probebad;
  }
  std::ifstream csv(argv[2]);
  std::string line;
  std::getline(csv,line);
  std::vector<Target>targets;
  while(std::getline(csv,line)){
    std::vector<std::string>a;
    size_t p=0;
    while(true){
      auto e=line.find(',',p);
      a.push_back(line.substr(p,e==std::string::npos?e:e-p));
      if(e==std::string::npos)break;
      p=e+1;
    }
    if(a[2]!="1")continue;
    Target t{
      {
        std::stod(a[0]),std::stod(a[1]),0
      },std::stod(a[3]),a[5]=="1"
    };
    if(column_clearance(t.p)<=eps)throw std::runtime_error("unclear target supplied");
    targets.push_back(t);
  }
  std::ofstream out(output_directory + "/physical-los-witnesses.csv"),miss(output_directory + "/physical-los-misses.csv"),nommiss(output_directory + "/physical-los-nominal-misses.csv"),probes(output_directory + "/physical-los-best-probes.csv");
  const std::string head="target_x_m,target_y_m,inside_warehouse_outer_bounds,column_horizontal_clearance_m,nominal_visible,nominal_waypoint,nominal_heading,fixed_27_visible,fixed_waypoint,fixed_heading,intended_yaw_rad,xy_tolerance_m,best_nominal_witness_passed_probes,best_waypoint,best_heading";
  out<<head<<'\n'<<std::setprecision(17);
  miss<<head<<'\n'<<std::setprecision(17);
  nommiss<<head<<'\n'<<std::setprecision(17);
  probes<<"target_x_m,target_y_m,waypoint,heading,position_probe,yaw_probe,yaw_error_rad,base_x_m,base_y_m,camera_x_m,camera_y_m,passed,failure_code,blocker\n"<<std::setprecision(17);
  int nominal=0,robust=0,nominalinternal=0,robustinternal=0;
  size_t calls=0;
  std::map<int,int>missreasons;
  for(size_t ti=0; ti<targets.size(); ti++){
    auto&t=targets[ti];
    int nom=-1,fix=-1,best=-1,bestpassed=-1;
    for(size_t wi=0; wi<route.size()&&fix<0; wi++){
      if(std::hypot(route[wi].x-t.p.x,route[wi].y-t.p.y)>sc::kUsableRangeM+0.0596)continue;
      for(int hi=0; hi<8; hi++){
        int ni=viewidx(wi,hi,0,1);
        calls++;
        if(classify(views[ni],t))continue;
        if(nom<0)nom=ni;
        int passed=0;
        for(int pos=0; pos<9; pos++)for(int yi=0; yi<3; yi++){
          calls++;
          passed+=classify(views[viewidx(wi,hi,pos,yi)],t)==0;
        }
        if(passed>bestpassed){
          bestpassed=passed;
          best=ni;
        }
        if(passed==27){
          fix=ni;
          break;
        }
      }
    }
    nominal+=nom>=0;
    robust+=fix>=0;
    nominalinternal+=(nom>=0&&t.internal);
    robustinternal+=(fix>=0&&t.internal);
    std::ostringstream row;
    row<<std::setprecision(17)<<t.p.x<<','<<t.p.y<<','<<t.internal<<','<<t.clear<<','<<(nom>=0)<<','<<(nom<0?0:views[nom].wi+1)<<','<<(nom<0?-1:views[nom].hi)<<','<<(fix>=0)<<','<<(fix<0?0:views[fix].wi+1)<<','<<(fix<0?-1:views[fix].hi)<<','<<(fix<0?0:views[fix].yaw)<<','<<(fix<0?0:route[views[fix].wi].position_tolerance_m)<<','<<std::max(bestpassed,0)<<','<<(best<0?0:views[best].wi+1)<<','<<(best<0?-1:views[best].hi)<<'\n';
    out<<row.str();
    if(fix<0)miss<<row.str();
    if(nom<0)nommiss<<row.str();
    if(best>=0){
      auto bv=views[best];
      for(int pos=0; pos<9; pos++)for(int yi=0; yi<3; yi++){
        auto&v=views[viewidx(bv.wi,bv.hi,pos,yi)];
        std::string blocker;
        int code=classify(v,t,&blocker);
        if(fix<0&&code)missreasons[code]++;
        probes<<t.p.x<<','<<t.p.y<<','<<v.wi+1<<','<<v.hi<<','<<pos<<','<<yi<<','<<(yi-1)*sc::kMaximumHeadingErrorRad<<','<<v.base.x<<','<<v.base.y<<','<<v.cam.x<<','<<v.cam.y<<','<<(code==0)<<','<<code<<','<<blocker<<'\n';
      }
    }
    if(ti%100==99)std::cerr<<"targets="<<ti+1<<" nominal="<<nominal<<" fixed27="<<robust<<'\n';
  }
  if(disagreements != 0) {
    throw std::runtime_error("independent mesh membership rays disagree");
  }
  json summary={
    {
      "target_set","continuous-column-clear native missed centers from boundary audit"
    },{
      "targets",targets.size()
    },{
      "waypoints",route.size()
    },{
      "headings_per_waypoint",8
    },{
      "nominal_visible",nominal
    },{
      "nominal_misses",targets.size()-nominal
    },{
      "fixed_27_visible",robust
    },{
      "fixed_27_misses",targets.size()-robust
    },{
      "internal_targets",std::count_if(targets.begin(),targets.end(),[](const Target & t){
        return t.internal;
      })
    },{
      "internal_nominal_visible",nominalinternal
    },{
      "internal_fixed_27_visible",robustinternal
    },{
      "nominal_base_slab_projection_collisions",basecollisions
    },{
      "minimum_nominal_base_slab_horizontal_clearance_m",minbaseclear
    },{
      "nominal_camera_slab_projection_collisions",nominalcamcollisions
    },{
      "all_probe_camera_slab_projection_collisions",probecamcollisions
    },{
      "total_camera_probes",views.size()
    },{
      "mesh_ray_disagreements",disagreements
    },{
      "single_view_calls",calls
    },{
      "slab_z_m",{
        0.02,1.8
      }
    },{
      "intersection_epsilon_m",eps
    },{
      "failure_codes",{
        {
          "1","camera intersects slab projection"
        },{
          "2","below radial minimum"
        },{
          "3","above radial maximum"
        },{
          "4","below optical depth minimum"
        },{
          "5","outside FOV"
        },{
          "6","projected collision LOS"
        }
      }
    },{
      "wall_seconds",std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()
    },{
      "full_coverage",false
    },{
      "limitations","Static cached fixed-source geometry; finite cell centers and 27 poses; conservative full-slab blockers; not current physical scene, continuous pose certificate, full body, image visibility, recognition or execution proof. Original negative map-boundary result remains valid."
    }
  };
  json reasons=json::object();
  for(auto[a,b]:missreasons)reasons[std::to_string(a)]=b;
  summary["best_nominal_witness_failed_probe_reasons_for_fixed_misses"]=reasons;
  std::ofstream(output_directory + "/physical-los-summary.json")<<summary.dump(2)<<'\n';
  std::cout<<summary.dump(2)<<'\n';
}
