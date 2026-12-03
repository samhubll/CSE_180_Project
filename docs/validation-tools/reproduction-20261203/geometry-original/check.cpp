// Offline two-placement collision audit only. No ROS/Gazebo API.
// Reuse existing source-body/closed-mesh math without running its grid main.
#define main preserved_body_occupancy_main
#include "/MRTP/CSE180/src/CSE_180_Project/docs/coverage-tools/body-occupancy.cpp"
#undef main
V unit(V p){double n=std::sqrt(dot(p,p));return p*(1/n);}
std::vector<V> world_vertices(const Body&b,V root,double yaw){
 T r=pose(json::array({root.x,root.y,root.z,0,0,yaw}));std::vector<V> v;
 for(auto p:b.vertices)v.push_back(r.f(p));return v;
}
std::vector<Plane> world_planes(const Body&b,V root,double yaw){
 T r=pose(json::array({root.x,root.y,root.z,0,0,yaw}));std::vector<Plane> out;
 for(auto p:b.planes){V n=r.rot(p.n);out.push_back({n,p.d+dot(n,root)});}return out;
}
std::vector<Plane> box_planes(const Solid&s){std::vector<Plane> ps;
 for(int k=0;k<3;k++)for(double sign:{-1.,1.}){V n{0,0,0};if(k==0)n.x=sign;if(k==1)n.y=sign;if(k==2)n.z=sign;n=s.tf.rot(n);ps.push_back({n,s.size[k]/2+dot(n,s.tf.p)});}return ps;
}
std::vector<V> box_vertices(const Solid&s){std::vector<V> out;for(int i=0;i<8;i++)out.push_back(s.tf.f({(i&1?1:-1)*s.size.x/2,(i&2?1:-1)*s.size.y/2,(i&4?1:-1)*s.size.z/2}));return out;}
json point(V p){return {p.x,p.y,p.z};}
// Positive distance on any normalized axis certifies disjoint convex bodies.
json separation(const std::vector<V>&a,const std::vector<Plane>&pa,const std::vector<V>&b,const std::vector<Plane>&pb){
 std::vector<V> axes;for(auto p:pa)axes.push_back(p.n);for(auto p:pb)axes.push_back(p.n);
 for(size_t i=0;i<a.size();i++)for(size_t j=i+1;j<a.size();j++)for(size_t k=0;k<b.size();k++)for(size_t l=k+1;l<b.size();l++){auto n=cross(a[j]-a[i],b[l]-b[k]);if(dot(n,n)>1e-20)axes.push_back(unit(n));}
 double best=-1e99;V axis{};double aa=0,ab=0,ba=0,bb=0;
 for(auto n:axes){double loA=1e99,hiA=-1e99,loB=1e99,hiB=-1e99;for(auto p:a){double d=dot(n,p);loA=std::min(loA,d);hiA=std::max(hiA,d);}for(auto p:b){double d=dot(n,p);loB=std::min(loB,d);hiB=std::max(hiB,d);}double gap=std::max(loA-hiB,loB-hiA);if(gap>best){best=gap;axis=n;aa=loA;ab=hiA;ba=loB;bb=hiB;}}
 return {{"maximum_separating_projection_gap_m",best},{"separating_axis",point(axis)},{"body_projection",{aa,ab}},{"fixed_projection",{ba,bb}},{"strictly_disjoint",best>1e-9}};
}
std::vector<V> clipped(Tri t,const std::vector<Plane>&planes,double margin){std::vector<V> poly={t.a,t.b,t.c};for(auto p:planes){poly=clipplane(poly,p,margin);if(poly.empty())break;}return poly;}
double area(const std::vector<V>&p){double a=0;for(size_t i=1;i+1<p.size();i++){auto n=cross(p[i]-p[0],p[i+1]-p[0]);a+=std::sqrt(dot(n,n))/2;}return a;}
bool bounds_overlap(const std::vector<V>&a,Tri t){for(int k=0;k<3;k++){double lo=1e99,hi=-1e99;for(auto v:a){lo=std::min(lo,v[k]);hi=std::max(hi,v[k]);}double tl=std::min({t.a[k],t.b[k],t.c[k]}),th=std::max({t.a[k],t.b[k],t.c[k]});if(hi<tl-1e-9||th<lo-1e-9)return false;}return true;}
int main(int argc,char**argv)try{
 if(argc==2 && std::string(argv[1])=="--self-test"){
  int checks=0;auto expect=[&](bool value){if(!value)throw std::runtime_error("synthetic geometry check failed");checks++;};
  Body a=box({{"name","synthetic"},{"size",{2,2,2}},{"poses",{{0,0,1,0,0,0}}}});auto av=world_vertices(a,{0,0,0},0);auto ap=world_planes(a,{0,0,0},0);
  Solid s;s.type="box";s.size={1,1,1};s.tf=pose(json::array({3,0,1,0,0,0}));
  expect(separation(av,ap,box_vertices(s),box_planes(s))["strictly_disjoint"].get<bool>());
  s.tf.p={0.2,0,1};expect(!separation(av,ap,box_vertices(s),box_planes(s))["strictly_disjoint"].get<bool>());
  s.tf.p={1.5,0,1};expect(std::abs(separation(av,ap,box_vertices(s),box_planes(s))["maximum_separating_projection_gap_m"].get<double>())<1e-12);
  s.tf=pose(json::array({3,0,1,.3,.2,.7}));expect(separation(av,ap,box_vertices(s),box_planes(s))["strictly_disjoint"].get<bool>());
  Tri inner{{-.1,-.1,1},{.1,-.1,1},{0,.1,1}},floor{{-3,-3,0},{3,-3,0},{0,3,0}},outside{{5,0,1},{5,1,1},{5,0,2}};
  expect(area(clipped(inner,ap,1e-6))>0);expect(clipped(floor,ap,1e-6).empty());expect(area(clipped(floor,ap,0))>0);expect(clipped(outside,ap,0).empty());
  expect(bounds_overlap(av,inner));expect(!bounds_overlap(av,outside));
  std::cout<<json({{"offline_synthetic_checks_passed",checks},{"live_api_called",false}}).dump()<<'\n';return 0;
 }
 if(argc!=3)throw std::runtime_error("SCENE OUTDIR");output_directory=argv[2];std::filesystem::create_directories(output_directory);load_geometry(argv[1]);
 Body female=box({{"name","female_source_collision"},{"size",{.76,.33,1.77}},{"poses",{{0,0,.9,0,0,0}}}});
 Body male_body=male("/root/.gz/fuel/fuel.gazebosim.org/openrobotics/models/malevisitoronphone/2/meshes/MaleVisitorStatic_Col.obj");
 json result={{"scope","Exact two selected source collision bodies against frozen static primitives and closed warehouse STL only; no live placement/E7/person-universal claim"},{"mesh_triangles",tris.size()},{"closed_mesh_components",components.size()},{"primitive_solids",solids.size()},{"cases",json::array()}};
 struct Case{std::string name;Body body;V root;double yaw;};
 for(auto cs:{Case{"e7-north-female",female,{-7.045,21.095,0},177.5*pi/180},Case{"e7-east-male",male_body,{14.465,9.995,0},0}}){
  auto vs=world_vertices(cs.body,cs.root,cs.yaw);auto planes=world_planes(cs.body,cs.root,cs.yaw);json j={{"scenario",cs.name},{"root",point(cs.root)},{"yaw_rad",cs.yaw},{"primitive_box_checks",json::array()},{"cylinders_aabb_disjoint",json::array()},{"mesh_strict_intersections",json::array()},{"mesh_boundary_contacts",json::array()}};
  bool all_primitives=true;double nearest=1e99;std::string nearest_name;
  for(auto&s:solids){
   if(s.type=="box"){
    auto r=separation(vs,planes,box_vertices(s),box_planes(s));r["name"]=s.name;
    if(!r["strictly_disjoint"].get<bool>())all_primitives=false;
    double gap=r["maximum_separating_projection_gap_m"];if(gap<nearest){nearest=gap;nearest_name=s.name;}
    j["primitive_box_checks"].push_back(r);
   }else{
    // These cylinder axes are vertical in the frozen scene; reject unknown tilt.
    if(std::abs(s.tf.r[2][2]-1)>1e-10)throw std::runtime_error("tilted cylinder");
    Solid box=s;box.type="box";box.size={2*s.radius,2*s.radius,s.length};auto r=separation(vs,planes,box_vertices(box),box_planes(box));r["name"]=s.name;
    if(!r["strictly_disjoint"].get<bool>())all_primitives=false;j["cylinders_aabb_disjoint"].push_back(r);
   }
  }
  int broad=0;for(size_t i=0;i<tris.size();i++){auto t=tris[i];if(!bounds_overlap(vs,t))continue;broad++;
   auto interior=clipped(t,planes,1e-6),contact=clipped(t,planes,0);
   if(area(interior)>1e-12){json p=json::array();for(auto v:interior)p.push_back(point(v));j["mesh_strict_intersections"].push_back({{"triangle_index",i},{"clipped_polygon_world",p},{"area_m2",area(interior)},{"body_interior_margin_m",1e-6}});}
   else if(!contact.empty()){json p=json::array();for(auto v:contact)p.push_back(point(v));j["mesh_boundary_contacts"].push_back({{"triangle_index",i},{"clipped_polygon_world",p},{"area_m2",area(contact)}});}
  }
  V center{};for(auto v:vs)center=center+v;center=center*(1./vs.size());bool inA=inmesh(center,{.371239,.529387,.763111}),inB=inmesh(center,{-.419437,.317239,.832189});
  j["body_interior_test_point_world"]=point(center);j["inside_closed_mesh_rayA"]=inA;j["inside_closed_mesh_rayB"]=inB;j["mesh_broadphase_triangles"]=broad;j["nearest_box_projection_gap_m"]=nearest;j["nearest_box_name"]=nearest_name;
  j["all_primitive_separation_certified"]=all_primitives;j["positive_mesh_penetration_witness"]=!j["mesh_strict_intersections"].empty();j["contained_in_mesh_witness"]=inA&&inB;
  j["no_penetration_against_frozen_geometry"]=all_primitives&&j["mesh_strict_intersections"].empty()&&!inA&&!inB;
  result["cases"].push_back(j);
 }
 std::ofstream(std::string(argv[2])+"/result.json")<<result.dump(2)<<'\n';std::cout<<result.dump(2)<<'\n';return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 2;}
