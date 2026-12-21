#include "null_velocity/world_mesh.hpp"
#include <catch2/catch_test_macros.hpp>
#include <cmath>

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
