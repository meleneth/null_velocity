#include "null_velocity/world_mesh.hpp"
#include <catch2/catch_test_macros.hpp>
#include <algorithm>
#include <cmath>
#include <set>
#include <utility>

TEST_CASE("native chase camera preserves legacy framing and clips in Vulkan depth") {
  const presentation::Camera camera{{0,0,0},{1,0,0},{0,1,0},{0,0,1},1280,720,648};
  const auto matrix=presentation::native_camera(camera).view_projection();
  const auto project=[&](std::array<float,4> point) {
    std::array<float,4> output{};
    for(std::size_t row=0;row<4;++row) for(std::size_t col=0;col<4;++col)
      output[row]+=matrix.values[col*4+row]*point[col];
    return output;
  };
  const auto result=project({2,1,10,1});
  REQUIRE(std::abs((result[0]/result[3]+1)*640-769.6F)<.01F);
  REQUIRE(std::abs((result[1]/result[3]+1)*360-273.6F)<.01F);
  const auto near=project({0,0,.8F,1});
  REQUIRE(std::abs(near[2]/near[3])<.0001F);
}
TEST_CASE("world stream emits indexed triangles with geometric normals") {
  presentation::MeshBatch batch;
  batch.polygon({.2F,.3F,.4F,1},{{0,0,0},{1,0,0},{1,1,0},{0,1,0}});
  REQUIRE(batch.road.vertices.size()==6);
  REQUIRE(batch.road.indices.size()==6);
  REQUIRE(batch.road.vertices[0].normal[2]==1);
  REQUIRE(batch.road.vertices[0].tint[3]==0);
  REQUIRE_NOTHROW(parallax::validate_mesh(batch.road.data()));
  batch.surface=presentation::Surface::vehicle;
  batch.polygon({1,1,1,1},{{0,0,0},{0,0,0},{0,0,0}});
  REQUIRE(batch.vehicle.vertices.empty());
  batch.polygon({1,1,1,1},{{0,0,0},{1,0,0},{1,1,0}});
  REQUIRE(batch.vehicle.vertices.size()==3);
  REQUIRE(batch.vehicle.vertices[0].tint[3]>0);
}
TEST_CASE("world lights are bounded and prioritized by camera distance") {
  presentation::MeshBatch batch;
  for(int i=30;i>=0;--i) batch.light({static_cast<double>(i),0,0},{1,1,1,1},2,5);
  const auto lights=batch.selected_lights({0,0,0});
  REQUIRE(lights.size()==parallax::max_point_lights);
  REQUIRE(lights.front().position.x==0);
  REQUIRE(lights.back().position.x==15);
}


namespace {
using Position=std::array<float,3>;
using Edge=std::array<Position,2>;
Edge edge(Position a,Position b) {
  return a<b ? Edge{a,b} : Edge{b,a};
}
std::set<Edge> mesh_edges(const presentation::MeshStream& stream) {
  std::set<Edge> result;
  for(std::size_t i=0;i<stream.indices.size();i+=3) {
    for(std::size_t j=0;j<3;++j) {
      const auto a=stream.vertices[stream.indices[i+j]].position;
      const auto b=stream.vertices[stream.indices[i+(j+1)%3]].position;
      result.insert(edge(a,b));
    }
  }
  return result;
}
presentation::MeshStream road_patch(const simulation::Frame& a,const simulation::Frame& b) {
  presentation::MeshStream mesh;
  mesh.strip({.2F,.3F,.4F,1},a,b,-a.width_m/2,a.width_m/2,-b.width_m/2,b.width_m/2);
  return mesh;
}
void require_shared_section(const presentation::MeshStream& before,const presentation::MeshStream& after,
                            const simulation::Frame& section,int count) {
  const auto a=mesh_edges(before),b=mesh_edges(after);
  const auto point=[&](int i) {
    const auto p=presentation::native_vector(section.surface(
      std::lerp(-section.width_m/2,section.width_m/2,static_cast<double>(i)/count)));
    return Position{p.x,p.y,p.z};
  };
  for(int i=0;i<count;++i) {
    const auto seam=edge(point(i),point(i+1));
    REQUIRE(a.contains(seam));
    REQUIRE(b.contains(seam));
  }
}
}
TEST_CASE("road strips share exact edges when cross-section tessellation changes") {
  const auto frame=[](double z,double sweep,double width) {
    return simulation::Frame{{0,0,z},{0,0,1},{1,0,0},{0,1,0},sweep,width};
  };
  const auto a=frame(0,0,12),b=frame(4,.6,16),c=frame(8,1.1,24);
  const auto ab=road_patch(a,b),bc=road_patch(b,c);
  REQUIRE(ab.indices.size()==3U*(1U+3U));
  REQUIRE(bc.indices.size()==3U*(3U+5U));
  require_shared_section(ab,bc,b,3);
  const auto d=frame(12,.6,16),e=frame(16,0,12);
  const auto cd=road_patch(c,d),de=road_patch(d,e);
  require_shared_section(cd,de,d,3);
  REQUIRE_NOTHROW(parallax::validate_mesh(ab.data()));
  REQUIRE_NOTHROW(parallax::validate_mesh(bc.data()));
  REQUIRE_NOTHROW(parallax::validate_mesh(cd.data()));
  REQUIRE_NOTHROW(parallax::validate_mesh(de.data()));
}
TEST_CASE("authored road patches share their cross-section edges throughout the course") {
  const auto course=simulation::make_course();
  constexpr int spacing=4000;
  for(const auto& route:course.routes()) {
    const auto& track=route.track;
    auto before=road_patch(track.sample(0),track.sample(spacing));
    for(int at=spacing;at<track.length_mm();at+=spacing) {
      CAPTURE(route.name,at);
      const auto shared=track.sample(at);
      auto after=road_patch(shared,track.sample(std::min(at+spacing,track.length_mm())));
      const int chords=std::max(1,static_cast<int>(std::ceil(shared.sweep_radians/0.25)));
      require_shared_section(before,after,shared,chords);
      before=std::move(after);
    }
  }
}
