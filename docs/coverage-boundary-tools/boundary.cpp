#include "geometry.hpp"
int main(int argc,char **argv){
  if(argc!=4){
    std::cerr<<"usage: boundary SCENE.json GAPS.csv OUTPUT_DIRECTORY\n";
    return 2;
  }
  output_directory=argv[3];
  std::filesystem::create_directories(output_directory);
  load_geometry(argv[1]);
  std::ofstream columns(output_directory + "/gap-continuous-columns.csv");
  columns<<"x_m,y_m,collision_free_vertical_segment_z_0.02_to_1.8m,min_horizontal_distance_to_fixed_collision_m,nearest_fixed_source,inside_warehouse_outer_xy_bounds\n"<<std::setprecision(12);
  std::ifstream csv(argv[2]);
  std::string line;
  std::getline(csv,line);
  std::vector<double> heights={
    0.02,0.05,0.1,0.3,0.5,0.8,1.0,1.5,1.8
  };
  std::vector<int>n(heights.size());
  int total=0,disagreements=0;
  std::map<std::string,int> nearest;
  std::ofstream out(output_directory + "/gap-collision-membership.csv");
  out<<"x_m,y_m";
  for(double h:heights)out<<",collision_at_z_"<<h<<"m";
  out<<'\n';
  out<<std::setprecision(12);
  while(std::getline(csv,line)){
    auto p=line.find(',');
    double x=std::stod(line.substr(0,p));
    line=line.substr(p+1);
    double y=std::stod(line.substr(0,line.find(',')));
    out<<x<<','<<y;
    auto dist=columndistance({
      x,y,0.02
    },!contains({
      x,y,0.02
    },disagreements).empty());
    columns<<x<<','<<y<<','<<(dist.first>1e-9)<<','<<dist.first<<','<<dist.second<<','<<(x>=-15&&x<=15&&y>=-25&&y<=25)<<'\n';
    for(size_t i=0; i<heights.size(); i++){
      std::string c=contains({
        x,y,heights[i]
      },disagreements);
      n[i]+=!c.empty();
      out<<','<<c;
    }
    out<<'\n';
    total++;
  }
  if(disagreements != 0) {
    throw std::runtime_error("independent mesh membership rays disagree");
  }
  json summary={
    {
      "native_gap_cell_centers",total
    },{
      "warehouse_mesh_triangles",tris.size()
    },{
      "warehouse_mesh_closed_components",components.size()
    },{
      "static_analytic_primitives",solids.size()
    },{
      "non_static_chairs_excluded",true
    },{
      "ray_direction_disagreements",disagreements
    }
  };
  json z=json::array();
  for(size_t i=0; i<heights.size(); i++)z.push_back({
    {
      "z_m",heights[i]
    },{
      "inside_fixed_collision",n[i]
    },{
      "outside_fixed_collision",total-n[i]
    }
  });
  summary["height_membership"]=z;
  std::ofstream(output_directory + "/summary.json")<<summary.dump(2)<<'\n';
  std::cout<<summary.dump(2)<<'\n';
}
