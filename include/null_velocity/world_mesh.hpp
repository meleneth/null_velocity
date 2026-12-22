#pragma once
#include "null_velocity/simulation.hpp"
#include <parallax/renderer.hpp>
#include <initializer_list>

namespace presentation {
struct WorldColor {float r,g,b,a;};
struct Camera {
  simulation::Vec3 eye,right,up,forward;
  double width,height,focal;
};
[[nodiscard]] parallax::Camera native_camera(const Camera& camera);
[[nodiscard]] parallax::Vec3 native_vector(simulation::Vec3 value);
struct MeshStream {
  std::vector<parallax::Vertex> vertices;
  std::vector<std::uint32_t> indices;
  void polygon(WorldColor color,std::initializer_list<simulation::Vec3> points);
  // Stitch independently tessellated cross-sections without T-junctions.
  void strip(WorldColor color,const simulation::Frame& a,const simulation::Frame& b,
             double left_a,double right_a,double left_b,double right_b,double height=0.0);
  [[nodiscard]] parallax::MeshData data() const {return {vertices,indices};}
};
enum class Surface {road,vehicle};
struct MeshBatch {
  MeshStream road,vehicle;
  Surface surface{Surface::road};
  std::vector<parallax::PointLight> lights;
  void polygon(WorldColor color,std::initializer_list<simulation::Vec3> points) {
    (surface==Surface::road?road:vehicle).polygon(color,points);
  }
  void light(simulation::Vec3 position,WorldColor tint,float intensity,float radius);
  [[nodiscard]] std::vector<parallax::PointLight> selected_lights(simulation::Vec3 eye) const;
};
} // namespace presentation
