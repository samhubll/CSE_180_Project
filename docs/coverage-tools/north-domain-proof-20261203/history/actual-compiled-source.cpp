// Narrow extension of the preserved ten-cell source-mesh/body crossing proof.
// Offline validation only: no ROS, route selection, person placements or model counts.
#define main preserved_body_audit_main
#include "/MRTP/CSE180/src/CSE_180_Project/docs/coverage-tools/body-occupancy.cpp"
#undef main
bool overlap_box(V lo,V hi,const Tri&t){for(int k=0;k<3;k++){double a=std::min({t.a[k],t.b[k],t.c[k]}),b=std::max({t.a[k],t.b[k],t.c[k]});if(b<lo[k]||a>hi[k])return false;}return true;}
bool in_component(V p,V direction,const Component&c){std::vector<double>hits;for(int i:c.ids){double t;if(rayhit(p,direction,tris[i],t))hits.push_back(t);}std::sort(hits.begin(),hits.end());size_t n=0;double last=-1e99;for(double t:hits)if(t-last>1e-7){n++;last=t;}return n%2;}
json xyz(V p){return {p.x,p.y,p.z};}
int main(int argc,char**argv)try{
 if(argc!=6)throw std::runtime_error("SCENE SOURCE_BODIES MALE_CSV FEMALE_CSV NEW_OUTPUT required");
 output_directory=argv[5];if(std::filesystem::exists(output_directory))throw std::runtime_error("New output required");std::filesystem::create_directories(output_directory);load_geometry(argv[1]);
 std::ifstream source(argv[2]);json entry;source>>entry;auto bodies=entry.at("bodies");
 V buildinglo{1e9,1e9,1e9},buildinghi{-1e9,-1e9,-1e9};std::vector<double>northplanes;
 for(auto t:tris){for(auto v:{t.a,t.b,t.c}){buildinglo={std::min(buildinglo.x,v.x),std::min(buildinglo.y,v.y),std::min(buildinglo.z,v.z)};buildinghi={std::max(buildinghi.x,v.x),std::max(buildinghi.y,v.y),std::max(buildinghi.z,v.z)};}if(t.a.y==t.b.y&&t.a.y==t.c.y&&t.a.y>24.9)northplanes.push_back(t.a.y);}
 if(tris.size()!=3192||components.size()!=19||buildinglo.x!=-15||buildinghi.x!=15||buildinghi.y!=25)throw std::runtime_error("Fixed source mesh changed");
 std::sort(northplanes.begin(),northplanes.end());northplanes.erase(std::unique(northplanes.begin(),northplanes.end()),northplanes.end());if(northplanes.size()!=3||northplanes.back()!=25)throw std::runtime_error("North planes changed");double inner=northplanes[northplanes.size()-2],outer=25,width=outer-inner;
 std::vector<int>northids;for(size_t i=0;i<components.size();i++){auto &c=components[i];if(c.lo.y>24.9&&c.hi.y==25&&c.lo.x==-15&&c.hi.x==15)northids.push_back(i);}if(northids.size()!=1)throw std::runtime_error("No unique complete source north-wall component");auto &north=components[northids[0]];
 json summaries=json::array(),allcells=json::array();int passed=0;auto check=[&](bool okay,const char*why){if(!okay)throw std::runtime_error(why);passed++;};
 check(overlap_box({0,0,0},{1,1,1},{{.5,-1,.5},{.5,2,.5},{.5,0,2}}),"AABB crossing check");check(!overlap_box({0,0,0},{1,1,1},{{2,0,0},{2,1,0},{2,0,1}}),"AABB separated check");
 for(int bi=0;bi<2;bi++){
  json e=bodies.at(bi);Body body=e.at("type")=="mesh"?male(e.at("path").get<std::string>().c_str()):box(e);for(auto p:e.at("poses"))check(p[3]==0&&p[4]==0&&p[5]==0,"Source body poses changed");
  V anchor{0,0,1.7};double margin=1e9,zlo=1e9,zhi=-1e9;for(auto plane:body.planes)margin=std::min(margin,plane.d-dot(plane.n,anchor));for(auto v:body.vertices){zlo=std::min(zlo,v.z);zhi=std::max(zhi,v.z);}check(margin>0,"Axis anchor is not strictly inside convex source body");check(zlo>=0&&zhi<2,"Source body heights changed");
  std::ifstream f(argv[3+bi]);std::string line;std::getline(f,line);check(line=="x_m,y_m,internal,all_yaws_proven_collision,certified_yaw_intervals,total_intervals,zero_margin_surface_intersections,first_unexcluded_yaw_degrees","Wrong body table schema");
  V rootlo{1e9,1e9,0},roothi{-1e9,-1e9,0};json cells=json::array();double gap=1e9;
  while(std::getline(f,line)){std::istringstream row(line);std::vector<std::string>fields;std::string a;while(std::getline(row,a,','))fields.push_back(a);if(fields.size()!=8)throw std::runtime_error("Malformed body table");if(fields[2]!="0"||fields[3]!="0")continue;double x=std::stod(fields[0]),y=std::stod(fields[1]);check(std::isfinite(x)&&std::isfinite(y)&&y-.015>outer&&x-.015>buildinglo.x&&x+.015<buildinghi.x,"Broader cell not wholly north or root-X outside building span");gap=std::min(gap,y-.015-outer);rootlo.x=std::min(rootlo.x,x-.015);rootlo.y=std::min(rootlo.y,y-.015);roothi.x=std::max(roothi.x,x+.015);roothi.y=std::max(roothi.y,y+.015);cells.push_back({x,y});}
  check(cells.size()==static_cast<size_t>(bi==0?1340:355),"Exact broader exterior cohort count changed");
  // For any body point in the source building's free interior, px is within
  // [-15,15] and py<=inner. Its segment to the strictly-interior body-axis
  // anchor must cross this whole north-wall slab. Convexity puts that crossing
  // strictly inside the body. The x bound below encloses every such crossing,
  // even where the full body's enclosing radius would extend past a corner.
  double wall_ylo=inner+width*.25,wall_yhi=inner+width*.75;
  double tmax=(roothi.y-wall_ylo)/(roothi.y-inner);check(tmax>0&&tmax<1,"Bad convex crossing fraction");
  double crosslo=(1-tmax)*rootlo.x+tmax*buildinglo.x,crosshi=(1-tmax)*roothi.x+tmax*buildinghi.x;
  constexpr double pad=1e-7;V walllo{crosslo-pad,wall_ylo,zlo-pad},wallhi{crosshi+pad,wall_yhi,zhi+pad};
  check(walllo.x>buildinglo.x&&wallhi.x<buildinghi.x&&walllo.y>inner&&wallhi.y<outer,"Wall prism touches source boundary");
  int overlapping=0;for(int i:north.ids)if(overlap_box(walllo,wallhi,tris[i]))overlapping++;
  V mid=(walllo+wallhi)*.5;bool member_a=in_component(mid,{.371239,.529387,.763111},north),member_b=in_component(mid,{-.419437,.317239,.832189},north);
  json summary={{"body",e.at("name")},{"selected_cells",cells.size()},{"root_square_half_side_m",.015},{"root_XY_bounds",{xyz(rootlo),xyz(roothi)}},{"whole_square_minimum_north_gap_m",gap},{"axis_anchor",xyz(anchor)},{"anchor_halfspace_margin_m",margin},{"body_z_bounds_m",{zlo,zhi}},{"all_yaw_anchor_invariant",true},{"crossing_t_upper_bound",tmax},{"north_wall_component",northids[0]},{"north_wall_component_triangles",north.ids.size()},{"wall_prism",{xyz(walllo),xyz(wallhi)}},{"boundary_triangles_overlapping_prism",overlapping},{"two_component_membership_rays",{member_a,member_b}},{"continuous_solid_wall_prism_proved",overlapping==0&&member_a&&member_b},{"all_whole_cells_all_yaws_cannot_enter_source_warehouse_interior",overlapping==0&&member_a&&member_b},{"outdoor_ground_absence_claimed",false}};
  summaries.push_back(summary);allcells.push_back({{"body",e.at("name")},{"center_xy",cells}});
  check(overlapping==0&&member_a&&member_b,"Solid north-wall prism not certified; retain residual cohort");
 }
 json result={{"scope","Continuous exact source north-wall/convex-body crossing proof for complete broader exterior cohorts; groundz0, whole03mroot squares, allyaw; no arbitrary-body/outdoor-floor/recognition/E7 claim"},{"warehouse_mesh_bounds",{xyz(buildinglo),xyz(buildinghi)}},{"warehouse_mesh_triangles",tris.size()},{"closed_components",components.size()},{"north_planes",northplanes},{"north_inner_used",inner},{"north_outer",outer},{"bodies",summaries},{"actual_checks_passed",passed},{"exterior_union_cells_domain_explained",1340},{"unexplained_exterior_union_cells_within_these_two_source_body_classes",0},{"generic_all_known_free_denominator_retained",1422292},{"generic_nominal_gap_area_m2_unchanged",3.1464},{"interior2575_or3D664_resolved",false},{"full_coverage",false},{"E7_PASS_claimed",false}};
 std::ofstream(output_directory+"/result.json")<<result.dump(2)<<'\n';std::ofstream(output_directory+"/selected-cells.json")<<allcells.dump(2)<<'\n';std::cout<<result.dump(2)<<'\n';return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}
