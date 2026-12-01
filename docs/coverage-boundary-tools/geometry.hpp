#ifndef CSE180_BOUNDARY_GEOMETRY_HPP
#define CSE180_BOUNDARY_GEOMETRY_HPP
// Offline validation only. No ROS/Gazebo APIs or person data.
#include <filesystem>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <numeric>
#include <set>
#include <string>
#include <sstream>
#include <stdexcept>
#include <vector>
#include <nlohmann/json.hpp>
using json=nlohmann::json;
std::string output_directory;
struct V {
  double x,y,z;
  double operator[](int k)const{
    return k==0?x:k==1?y:z;
  }
};
V operator+(V a,V b){
  return{
    a.x+b.x,a.y+b.y,a.z+b.z
  };
}
V operator-(V a,V b){
  return{
    a.x-b.x,a.y-b.y,a.z-b.z
  };
}
V operator*(V a,double b){
  return{
    a.x*b,a.y*b,a.z*b
  };
}
double dot(V a,V b){
  return a.x*b.x+a.y*b.y+a.z*b.z;
}
V cross(V a,V b){
  return{
    a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x
  };
}
// Rigid transform: Rz(yaw) * Ry(pitch) * Rx(roll), followed by translation.
struct T {
  double r[3][3]={
    {
      1,0,0
    },{
      0,1,0
    },{
      0,0,1
    }
  };
  V p{
    0,0,0
  };
  V rot(V a)const{
    return{
      dot({
        r[0][0],r[0][1],r[0][2]
      },a),dot({
        r[1][0],r[1][1],r[1][2]
      },a),dot({
        r[2][0],r[2][1],r[2][2]
      },a)
    };
  }
  V f(V a)const{
    return rot(a)+p;
  }
  V inv(V a)const{
    a=a-p;
    return{
      r[0][0]*a.x+r[1][0]*a.y+r[2][0]*a.z,r[0][1]*a.x+r[1][1]*a.y+r[2][1]*a.z,r[0][2]*a.x+r[1][2]*a.y+r[2][2]*a.z
    };
  }
};
T operator*(const T&a,const T&b){
  T t;
  for(int i=0; i<3; i++)for(int j=0; j<3; j++){
    t.r[i][j]=0;
    for(int k=0; k<3; k++)t.r[i][j]+=a.r[i][k]*b.r[k][j];
  }
  t.p=a.f(b.p);
  return t;
}
T pose(const json&p){
  double a=p[3],b=p[4],c=p[5];
  double ca=cos(a),sa=sin(a),cb=cos(b),sb=sin(b),cc=cos(c),sc=sin(c);
  T t;
  t.p={
    p[0],p[1],p[2]
  };
  double r[3][3]={
    {
      cc*cb,cc*sb*sa-sc*ca,cc*sb*ca+sc*sa
    },{
      sc*cb,sc*sb*sa+cc*ca,sc*sb*ca-cc*sa
    },{
      -sb,cb*sa,cb*ca
    }
  };
  std::memcpy(t.r,r,sizeof r);
  return t;
}
struct Tri{
  V a,b,c;
};
struct Component{
  std::vector<int>ids;
  V lo{
    1e9,1e9,1e9
  },hi{
    -1e9,-1e9,-1e9
  };
  double volume=0;
};
std::vector<Tri> tris;
std::vector<Component> components;
struct Solid{
  std::string name,type;
  T tf;
  V size;
  double radius=0,length=0;
};
std::vector<Solid> solids;
int find(std::vector<int>&p,int a){
  return p[a]==a?a:p[a]=find(p,p[a]);
}
void join(std::vector<int>&p,int a,int b){
  a=find(p,a);
  b=find(p,b);
  p[a]=b;
}
std::array<double,3> key(V a){
  return{
    a.x,a.y,a.z
  };
}
void loadmesh(const std::string&path,T tf,V scale){
  std::ifstream f(path,std::ios::binary);
  char header[80];
  uint32_t n;
  f.read(header,80);
  f.read(reinterpret_cast<char*>(&n),4);
  for(uint32_t i=0; i<n; i++){
    float v[12];
    uint16_t attr;
    f.read(reinterpret_cast<char*>(v),48);
    f.read(reinterpret_cast<char*>(&attr),2);
    auto p=[&](int j){
      return tf.f({
        v[j]*scale.x,v[j+1]*scale.y,v[j+2]*scale.z
      });
    };
    tris.push_back({
      p(3),p(6),p(9)
    });
  }
  if(!f)throw std::runtime_error("bad STL");
}
// Require closed triangle components, then use their union for solid occupancy.
// Counting all components together would incorrectly XOR overlapping solids.
void meshcomponents(){
  std::map<std::array<double,3>,int> vertex;
  std::map<std::pair<int,int>,std::vector<int>>edges;
  std::vector<int>p(tris.size());
  std::iota(p.begin(),p.end(),0);
  for(size_t i=0; i<tris.size(); i++){
    auto t=tris[i];
    std::array<int,3>v;
    int j=0;
    for(V a:{
      t.a,t.b,t.c
    }){
      auto k=key(a);
      if(!vertex.count(k))vertex[k]=vertex.size();
      v[j++]=vertex[k];
    }
    for(int k=0; k<3; k++){
      int a=v[k],b=v[(k+1)%3];
      if(a>b)std::swap(a,b);
      edges[{
        a,b
      }].push_back(i);
    }
  }
  std::map<size_t,int> multiplicity;
  for(auto &e:edges){
    multiplicity[e.second.size()]++;
    if(e.second.size()!=2)throw std::runtime_error("nonclosed mesh");
    join(p,e.second[0],e.second[1]);
  }
  std::map<int,int>cs;
  for(size_t i=0; i<tris.size(); i++){
    int root=find(p,i);
    if(!cs.count(root)){
      cs[root]=components.size();
      components.emplace_back();
    }
    auto&c=components[cs[root]];
    c.ids.push_back(i);
    auto t=tris[i];
    c.volume+=dot(t.a,cross(t.b,t.c))/6;
    for(V a:{
      t.a,t.b,t.c
    }){
      c.lo={
        std::min(c.lo.x,a.x),std::min(c.lo.y,a.y),std::min(c.lo.z,a.z)
      };
      c.hi={
        std::max(c.hi.x,a.x),std::max(c.hi.y,a.y),std::max(c.hi.z,a.z)
      };
    }
  }
  json arr=json::array();
  for(size_t i=0; i<components.size(); i++){
    auto&c=components[i];
    arr.push_back({
      {
        "id",i
      },{
        "triangles",c.ids.size()
      },{
        "minimum",{
          c.lo.x,c.lo.y,c.lo.z
        }
      },{
        "maximum",{
          c.hi.x,c.hi.y,c.hi.z
        }
      },{
        "signed_volume_m3",c.volume
      }
    });
  }
  std::ofstream(output_directory + "/mesh-components.json")<<arr.dump(2)<<'\n';
}
bool rayhit(V p,V d,const Tri&t,double &out){
  V e1=t.b-t.a,e2=t.c-t.a,h=cross(d,e2);
  double det=dot(e1,h);
  if(std::abs(det)<1e-12)return false;
  double inv=1/det;
  V s=p-t.a;
  double u=inv*dot(s,h);
  if(u < -1e-10 || u>1+1e-10)return false;
  V q=cross(s,e1);
  double v=inv*dot(d,q);
  if(v < -1e-10 ||u+v>1+1e-10)return false;
  double dist=inv*dot(e2,q);
  if(dist<=1e-10)return false;
  out=dist;
  return true;
}
bool inmesh(V p,V dir){
  for(auto &c:components){
    if(p.x<c.lo.x||p.x>c.hi.x||p.y<c.lo.y||p.y>c.hi.y||p.z<c.lo.z||p.z>c.hi.z)continue;
    std::vector<double> ts;
    for(int i:c.ids){
      double t;
      if(rayhit(p,dir,tris[i],t))ts.push_back(t);
    }
    std::sort(ts.begin(),ts.end());
    size_t n=0;
    double last=-1e99;
    for(double t:ts){
      if(t-last>1e-7){
        n++;
        last=t;
      }
    }
    if(n%2)return true;
  }
  return false;
}
bool insolid(V p,const Solid&s){
  V q=s.tf.inv(p);
  const double e=1e-10;
  if(s.type=="box")return std::abs(q.x)<=s.size.x/2+e&&std::abs(q.y)<=s.size.y/2+e&&std::abs(q.z)<=s.size.z/2+e;
  return q.x*q.x+q.y*q.y<=s.radius*s.radius+e&&std::abs(q.z)<=s.length/2+e;
}
std::string contains(V p,int &disagreements){
  bool a=inmesh(p,{
    0.371239,0.529387,0.763111
  });
  bool b=inmesh(p,{
    -0.419437,0.317239,0.832189
  });
  if(a!=b)disagreements++;
  std::string result=a?"warehouse":"";
  for(auto&s:solids)if(insolid(p,s)){
    if(!result.empty())result+=';';
    result+=s.name;
  }
  return result;
}
// Clip surfaces to the declared vertical slab before projecting onto xy.
// A low-end interior test supplements surface projections for tall solids.
struct Projected {
  std::string name;
  std::vector<V> points;
};
std::vector<Projected> projected;
std::vector<V> clip(std::vector<V> poly,double h,bool above){
  std::vector<V> o;
  if(poly.empty())return o;
  V a=poly.back();
  bool ain=above?a.z>=h:a.z<=h;
  for(V b:poly){
    bool bin=above?b.z>=h:b.z<=h;
    if(ain!=bin){
      double t=(h-a.z)/(b.z-a.z);
      o.push_back(a+(b-a)*t);
    }
    if(bin)o.push_back(b);
    a=b;
    ain=bin;
  }
  return o;
}
void addprojected(std::string name,Tri t){
  auto p=clip(clip({
    t.a,t.b,t.c
  },0.02,true),1.8,false);
  if(!p.empty())projected.push_back({
    name,p
  });
}
void setup_projection(){
  for(auto&t:tris)addprojected("warehouse",t);
  int face[12][3]={
    {
      0,1,3
    },{
      0,3,2
    },{
      4,6,7
    },{
      4,7,5
    },{
      0,4,5
    },{
      0,5,1
    },{
      2,3,7
    },{
      2,7,6
    },{
      0,2,6
    },{
      0,6,4
    },{
      1,5,7
    },{
      1,7,3
    }
  };
  for(auto&s:solids){
    if(s.type!="box")continue;
    std::array<V,8>vs;
    for(int i=0; i<8; i++)vs[i]=s.tf.f({
      (i&1?1:-1)*s.size.x/2,(i&2?1:-1)*s.size.y/2,(i&4?1:-1)*s.size.z/2
    });
    for(auto&f:face)addprojected(s.name,{
      vs[f[0]],vs[f[1]],vs[f[2]]
    });
  }
}
double cross2(V a,V b,V c){
  return(b.x-a.x)*(c.y-a.y)-(b.y-a.y)*(c.x-a.x);
}
double segmentdistance(V p,V a,V b){
  V ab=b-a;
  double n=ab.x*ab.x+ab.y*ab.y;
  double t=n==0?0:std::clamp(((p.x-a.x)*ab.x+(p.y-a.y)*ab.y)/n,0.0,1.0);
  return std::hypot(p.x-a.x-t*ab.x,p.y-a.y-t*ab.y);
}
double triangledistance(V p,V a,V b,V c){
  double area=cross2(a,b,c);
  if(std::abs(area)>1e-14){
    double d=cross2(a,b,p),e=cross2(b,c,p),f=cross2(c,a,p);
    if((d>=-1e-12&&e>=-1e-12&&f>=-1e-12)||(d<=1e-12&&e<=1e-12&&f<=1e-12))return 0;
  }
  return std::min({
    segmentdistance(p,a,b),segmentdistance(p,b,c),segmentdistance(p,c,a)
  });
}
std::pair<double,std::string> columndistance(V p,bool baseinside){
  if(baseinside)return {
    0,"base_point_inside_collision"
  };
  double d=1e99;
  std::string nearest;
  for(auto&poly:projected){
    if(poly.points.size()==1){
      double n=std::hypot(p.x-poly.points[0].x,p.y-poly.points[0].y);
      if(n<d){
        d=n;
        nearest=poly.name;
      }
    }
    else if(poly.points.size()==2){
      double n=segmentdistance(p,poly.points[0],poly.points[1]);
      if(n<d){
        d=n;
        nearest=poly.name;
      }
    }
    else for(size_t i=1; i+1<poly.points.size(); i++){
      double n=triangledistance(p,poly.points[0],poly.points[i],poly.points[i+1]);
      if(n<d){
        d=n;
        nearest=poly.name;
      }
    }
  }
  for(auto&s:solids){
    if(s.type!="cylinder")continue;
    if(std::abs(s.tf.r[2][2]-1)>1e-10)throw std::runtime_error("tilted cylinder projection unsupported");
    if(s.tf.p.z+s.length/2<0.02||s.tf.p.z-s.length/2>1.8)continue;
    double n=std::max(0.0,std::hypot(p.x-s.tf.p.x,p.y-s.tf.p.y)-s.radius);
    if(n<d){
      d=n;
      nearest=s.name;
    }
  }
  return {
    d,nearest
  };
}
void load_geometry(const std::string & scene_path){
  std::ifstream sf(scene_path);
  json scene;
  sf>>scene;
  for(auto&m:scene){
    if(!m["static"].get<bool>())continue;
    T mt=pose(m["world_pose"])*pose(m["model_pose"]);
    for(auto&g:m["collisions"]){
      T tf=mt*pose(g["link_pose"])*pose(g["collision_pose"]);
      std::string type=g["type"];
      if(type=="mesh"){
        auto s=g["scale"];
        loadmesh(g["path"],tf,{
          s[0],s[1],s[2]
        });
      }
      else{
        Solid s;
        s.name=m["name"].get<std::string>()+"/"+g["name"].get<std::string>();
        s.type=type;
        s.tf=tf;
        if(type=="box"){
          auto a=g["size"];
          s.size={
            a[0],a[1],a[2]
          };
        }
        else{
          s.radius=g["radius"];
          s.length=g["length"];
        }
        solids.push_back(s);
      }
    }
  }
  meshcomponents();
  setup_projection();
}
#endif
