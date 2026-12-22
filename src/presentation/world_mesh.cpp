#include "null_velocity/world_mesh.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace presentation {
namespace {
simulation::Vec3 cross(simulation::Vec3 a,simulation::Vec3 b) {
  return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};
}
}
parallax::Vec3 native_vector(simulation::Vec3 value) {
  return {static_cast<float>(value.x),static_cast<float>(value.y),static_cast<float>(value.z)};
}
parallax::Camera native_camera(const Camera& camera) {
  const auto r=native_vector(camera.right),u=native_vector(camera.up),f=native_vector(camera.forward);
  // Preserve the original left-handed track basis and 47%-height chase horizon.
  const parallax::Mat4 view{{r.x,u.x,-f.x,0,r.y,u.y,-f.y,0,r.z,u.z,-f.z,0,
    static_cast<float>(-simulation::dot(camera.right,camera.eye)),
    static_cast<float>(-simulation::dot(camera.up,camera.eye)),
    static_cast<float>(simulation::dot(camera.forward,camera.eye)),1}};
  auto projection=parallax::perspective(static_cast<float>(2.0*std::atan(camera.height/(2.0*camera.focal))),
    static_cast<float>(camera.width/camera.height),.8F,520.0F);
  projection.values[9]=.06F;
  return {view,projection};
}
void MeshStream::polygon(WorldColor color,std::initializer_list<simulation::Vec3> points) {
  if(points.size()<3) return;
  if(points.size()-2U>(std::numeric_limits<std::uint32_t>::max()-vertices.size())/3U) throw std::runtime_error("world mesh exceeds index range");
  const auto* a=points.begin();
  // Each triangle receives a geometric normal; degenerate transition wedges
  // are skipped rather than submitting nonfinite normals to the GPU.
  for(std::size_t i=1;i+1<points.size();++i) {
    const auto n=cross(a[i]-a[0],a[i+1]-a[0]);
    const double length=std::sqrt(simulation::dot(n,n));
    if(length<=1e-8) continue;
    const auto unit=native_vector(n*(1.0/length));
    const float emission=std::clamp((std::max({color.r,color.g,color.b})-.58F)*1.5F,0.0F,.8F);
    const auto linear=[](float v){return std::pow(std::clamp(v,0.0F,1.0F),1.65F);};
    for(const auto p:{a[0],a[i],a[i+1]}) {
      const auto v=native_vector(p);
      indices.push_back(static_cast<std::uint32_t>(vertices.size()));
      vertices.push_back({{v.x,v.y,v.z},{unit.x,unit.y,unit.z},{.5F,.5F},
        {linear(color.r),linear(color.g),linear(color.b),emission}});
    }
  }
}
void MeshStream::strip(WorldColor color,const simulation::Frame& a,const simulation::Frame& b,
                       double left_a,double right_a,double left_b,double right_b,double height) {
  // A cross-section's vertices must depend only on that cross-section, not
  // on its neighbour. Using the maximum sweep of a patch on both ends leaves
  // cracks where adjacent patches choose different chord counts.
  const auto count=[](const simulation::Frame& frame,double left,double right) {
    const double span=frame.sweep_radians*(right-left)/frame.width_m;
    return std::max(1,static_cast<int>(std::ceil(span/0.25)));
  };
  const int na=count(a,left_a,right_a),nb=count(b,left_b,right_b);
  const auto point=[height](const simulation::Frame& frame,double left,double right,int i,int n) {
    return frame.surface(std::lerp(left,right,static_cast<double>(i)/n),height);
  };
  int ia=0,ib=0;
  auto pa=point(a,left_a,right_a,ia,na),pb=point(b,left_b,right_b,ib,nb);
  // Zip the two polylines in normalized lateral order. Compare fractions as
  // integers, so shared steps are exact and the winding stays consistent.
  while(ia<na || ib<nb) {
    const auto next_a=static_cast<std::int64_t>(ia+1)*nb;
    const auto next_b=static_cast<std::int64_t>(ib+1)*na;
    if(ia<na && ib<nb && next_a==next_b) {
      const auto qa=point(a,left_a,right_a,++ia,na);
      const auto qb=point(b,left_b,right_b,++ib,nb);
      polygon(color,{pa,qa,qb,pb});
      pa=qa;pb=qb;
    } else if(ia<na && (ib==nb || next_a<next_b)) {
      const auto qa=point(a,left_a,right_a,++ia,na);
      polygon(color,{pa,qa,pb});
      pa=qa;
    } else {
      const auto qb=point(b,left_b,right_b,++ib,nb);
      polygon(color,{pa,qb,pb});
      pb=qb;
    }
  }
}
void MeshBatch::light(simulation::Vec3 position,WorldColor tint,float intensity,float radius) {
  lights.push_back({native_vector(position),{tint.r,tint.g,tint.b},intensity,radius});
}
std::vector<parallax::PointLight> MeshBatch::selected_lights(simulation::Vec3 eye) const {
  auto result=lights;
  const auto score=[&](const parallax::PointLight& p) {
    const double x=static_cast<double>(p.position.x)-eye.x,y=static_cast<double>(p.position.y)-eye.y,z=static_cast<double>(p.position.z)-eye.z;
    return static_cast<double>(p.intensity*p.radius)/(1.0+.04*(x*x+y*y+z*z));
  };
  std::stable_sort(result.begin(),result.end(),[&](const auto& a,const auto& b){return score(a)>score(b);});
  if(result.size()>parallax::max_point_lights) result.resize(parallax::max_point_lights);
  return result;
}
} // namespace presentation
