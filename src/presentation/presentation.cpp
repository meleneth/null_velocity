#include "null_velocity/presentation.hpp"

#include <SDL3/SDL.h>
#include <algorithm>
#include <bit>
#include <array>
#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

namespace presentation {
namespace {
using simulation::Vec3;
using simulation::dot;
using Color = SDL_FColor;

Vec3 cross(Vec3 a, Vec3 b) {
  return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x};
}
Vec3 normal(Vec3 v) { return v * (1.0 / std::sqrt(dot(v,v))); }

struct Camera {
  Vec3 eye, right, up, forward;
  double width, height, focal;
  Vec3 to_view(Vec3 p) const {
    const Vec3 d = p-eye;
    return {dot(d,right),dot(d,up),dot(d,forward)};
  }
};

constexpr Color road_dark{0.075F,0.105F,0.14F,1.0F};
constexpr Color road_light{0.11F,0.15F,0.20F,1.0F};
constexpr Color cyan{0.12F,0.88F,0.96F,1.0F};
constexpr Color orange{1.0F,0.30F,0.13F,1.0F};
constexpr Color side{0.20F,0.29F,0.36F,1.0F};
constexpr Color target_color{0.94F,0.25F,0.80F,1.0F};
constexpr Color boost_color{0.14F,0.95F,0.56F,1.0F};

struct Palette { Color dark,light,structure,accent; Uint8 sky_r,sky_g,sky_b; };
Palette palette(simulation::Theme theme) {
  switch (theme) {
  case simulation::Theme::furnace: return {{0.14F,0.075F,0.065F,1},{0.21F,0.105F,0.08F,1},
    {0.34F,0.14F,0.10F,1},{1.0F,0.34F,0.12F,1},31,9,17};
  case simulation::Theme::copper: return {{0.12F,0.105F,0.075F,1},{0.2F,0.15F,0.09F,1},
    {0.33F,0.24F,0.14F,1},{1.0F,0.67F,0.27F,1},22,14,12};
  case simulation::Theme::prism: return {{0.095F,0.07F,0.17F,1},{0.15F,0.105F,0.24F,1},
    {0.23F,0.18F,0.36F,1},{0.80F,0.31F,1.0F,1},16,9,32};
  case simulation::Theme::sky: return {{0.06F,0.14F,0.19F,1},{0.09F,0.21F,0.27F,1},
    {0.14F,0.31F,0.40F,1},{0.19F,0.92F,1.0F,1},7,23,39};
  case simulation::Theme::relay: return {road_dark,road_light,side,cyan,8,13,26};
  }
  return {road_dark,road_light,side,cyan,8,13,26};
}

// All opaque triangles retain painter order, but are sent in one SDL geometry batch.
struct MeshBatch {
  std::vector<SDL_Vertex> vertices;
  std::vector<int> indices;
  MeshBatch() {
    vertices.reserve(16000);
    indices.reserve(24000);
  }
  void draw(SDL_Renderer* renderer) const {
    if (!indices.empty()) {
      SDL_RenderGeometry(renderer,nullptr,vertices.data(),static_cast<int>(vertices.size()),
                         indices.data(),static_cast<int>(indices.size()));
    }
  }
};

// Clip polygons against the camera near plane before perspective projection.
void polygon(MeshBatch& batch, const Camera& camera, Color color,
             std::initializer_list<Vec3> world) {
  constexpr double near = 0.8;
  // A convex quad clipped against one plane has at most five vertices.
  std::array<Vec3,6> clipped{};
  std::size_t count{};
  Vec3 previous = camera.to_view(*(world.end()-1));
  for (const auto p : world) {
    const Vec3 current = camera.to_view(p);
    if ((previous.z >= near) != (current.z >= near)) {
      const double t = (near-previous.z)/(current.z-previous.z);
      clipped[count++] = previous+(current-previous)*t;
    }
    if (current.z >= near) { clipped[count++] = current; }
    previous = current;
  }
  if (count < 3) { return; }
  const int base = static_cast<int>(batch.vertices.size());
  for (std::size_t i=0;i<count;++i) {
    const auto p = clipped[i];
    const auto x = static_cast<float>(camera.width*0.5+camera.focal*p.x/p.z);
    const auto y = static_cast<float>(camera.height*0.47-camera.focal*p.y/p.z);
    batch.vertices.push_back({{x,y},color,{0.0F,0.0F}});
  }
  for (std::size_t i=1; i+1<count; ++i) {
    batch.indices.push_back(base);
    batch.indices.push_back(base+static_cast<int>(i));
    batch.indices.push_back(base+static_cast<int>(i+1));
  }
}

void strip_v(MeshBatch& batch,const Camera& camera,Color color,
             const simulation::Frame& a,const simulation::Frame& b,
             double left_a,double right_a,double left_b,double right_b,double height=0.0) {
  const double span=std::max(a.sweep_radians*(right_a-left_a)/a.width_m,
                             b.sweep_radians*(right_b-left_b)/b.width_m);
  const int count=std::max(1,static_cast<int>(std::ceil(span/0.25)));
  for(int i=0;i<count;++i) {
    const double t=static_cast<double>(i)/count;
    const double u=static_cast<double>(i+1)/count;
    polygon(batch,camera,color,{a.surface(std::lerp(left_a,right_a,t),height),
      a.surface(std::lerp(left_a,right_a,u),height),b.surface(std::lerp(left_b,right_b,u),height),
      b.surface(std::lerp(left_b,right_b,t),height)});
  }
}
void strip(MeshBatch& batch,const Camera& camera,Color color,
           const simulation::Frame& a,const simulation::Frame& b,
           double left,double right,double height=0.0) {
  strip_v(batch,camera,color,a,b,left,right,left,right,height);
}

constexpr double tau=6.283185307179586;
void ring(MeshBatch& batch,const Camera& camera,Vec3 center,Vec3 right,Vec3 up,
          double radius,double thickness,Color color,int slices=20) {
  const double inner=std::max(0.0,radius-thickness);
  for(int i=0;i<slices;++i) {
    const double a=tau*static_cast<double>(i)/slices;
    const double b=tau*static_cast<double>(i+1)/slices;
    const Vec3 d=right*std::cos(a)+up*std::sin(a);
    const Vec3 e=right*std::cos(b)+up*std::sin(b);
    polygon(batch,camera,color,{center+d*inner,center+d*radius,center+e*radius,center+e*inner});
  }
}
void spark(MeshBatch& batch,const Camera& camera,Vec3 location,double size,Color color) {
  const Vec3 x=camera.right*size,y=camera.up*size;
  polygon(batch,camera,color,{location+x,location+y,location-x,location-y});
}
void draw_effect(MeshBatch& batch,const Camera& camera,const simulation::Course& course,
                 const simulation::State& state,const simulation::Effect& effect) {
  if(effect.kind==simulation::EffectKind::none || effect.tick==0 || state.tick<effect.tick) { return; }
  const double age=static_cast<double>(state.tick-effect.tick)/simulation::tick_rate;
  if(age>0.85) { return; }
  const auto& track=course.route(effect.route_id).track;
  const auto frame=track.sample(static_cast<double>(effect.distance_mm));
  const double lateral=static_cast<double>(effect.lateral_mm)/1000.0;
  const Vec3 center=frame.surface(lateral,1.1);
  const double depth=dot(center-camera.eye,camera.forward);
  if(depth < -20.0 || depth>500.0) { return; }
  if (effect.kind==simulation::EffectKind::hostile_fire) {
    if (age>0.16) { return; }
    for(int at=effect.end_mm;at<effect.distance_mm;at+=5000) {
      const auto a=track.sample(static_cast<double>(at));
      const auto b=track.sample(static_cast<double>(std::min(at+5000,effect.distance_mm)));
      strip(batch,camera,orange,a,b,lateral-0.6,lateral+0.6,0.8);
      polygon(batch,camera,{1.0F,0.45F,0.15F,1.0F},{a.surface(lateral,0.2),a.surface(lateral,1.35),
        b.surface(lateral,1.35),b.surface(lateral,0.2)});
    }
    return;
  }
  const bool blast=effect.kind==simulation::EffectKind::blast || effect.kind==simulation::EffectKind::impact;
  const Color color=blast ? Color{1.0F,0.51F,0.15F,1.0F} :
    (effect.kind==simulation::EffectKind::repair ? cyan : boost_color);
  const double radius=(blast?1.0:0.7)+age*(blast?12.0:8.0);
  ring(batch,camera,center,camera.right,camera.up,radius,std::max(0.08,0.45-age*0.38),color);
  ring(batch,camera,center,camera.right,camera.up,radius*0.64,0.17,{1.0F,0.95F,0.68F,1.0F},16);
  const int count=blast?22:12;
  for(int i=0;i<count;++i) {
    const double angle=static_cast<double>(i)*2.399963+static_cast<double>(effect.tick%97)*0.09;
    const double velocity=5.0+static_cast<double>((i*13)%12);
    const Vec3 direction=frame.right*std::cos(angle)+frame.up*std::sin(angle);
    const Vec3 particle=center+direction*(age*velocity)+frame.forward*(age*static_cast<double>(i%7-3)*2.0);
    spark(batch,camera,particle,std::max(0.025,0.30*(1.0-age/0.85)),
          i%3==0 ? Color{1.0F,0.95F,0.75F,1.0F} : color);
  }
}

void feature(MeshBatch& batch, const Camera& camera,
             const simulation::Track& track, const simulation::Feature& item,double animation) {
  const double at = static_cast<double>(item.distance_mm);
  const double left = static_cast<double>(item.lateral_mm-item.half_width_mm)/1000.0;
  const double right = static_cast<double>(item.lateral_mm+item.half_width_mm)/1000.0;
  const auto frame = track.sample(at);
  if (item.kind == simulation::FeatureKind::boost) {
    const auto back=track.sample(at-9000.0);
    strip(batch,camera,{0.04F,0.36F,0.25F,1.0F},back,frame,left,right,0.045);
    const double mid=(left+right)*0.5;
    for(int i=0;i<5;++i) {
      const double offset=static_cast<double>(i)*1600.0+std::fmod(animation*7500.0,1600.0);
      const auto a=track.sample(at-9000.0+offset);
      const auto b=track.sample(at-8300.0+offset);
      polygon(batch,camera,boost_color,{a.surface(left,0.07),a.surface(right,0.07),
        b.surface(mid,0.10)});
    }
  } else if (item.kind==simulation::FeatureKind::repair) {
    const double mid=(left+right)*0.5;
    const Vec3 center=frame.surface(mid,1.25+0.3*std::sin(animation*4.0));
    const Vec3 right_axis=frame.surface_right(mid)*std::cos(animation*2.3)+frame.forward*std::sin(animation*2.3);
    const Vec3 up_axis=frame.surface_up(mid);
    ring(batch,camera,center,right_axis,up_axis,1.7,0.16,cyan);
    polygon(batch,camera,{0.85F,1.0F,1.0F,1.0F},{center-right_axis*0.22-up_axis*1.05,
      center+right_axis*0.22-up_axis*1.05,center+right_axis*0.22+up_axis*1.05,center-right_axis*0.22+up_axis*1.05});
    polygon(batch,camera,{0.85F,1.0F,1.0F,1.0F},{center-right_axis*1.05-up_axis*0.22,
      center+right_axis*1.05-up_axis*0.22,center+right_axis*1.05+up_axis*0.22,center-right_axis*1.05+up_axis*0.22});
  } else if (item.kind==simulation::FeatureKind::target) {
    const double mid=(left+right)*0.5;
    const double radius=std::max(1.1,(right-left)*0.65);
    const Vec3 center=frame.surface(mid,1.35+0.25*std::sin(animation*5.0+at/100000.0));
    const Vec3 up_axis=frame.surface_up(mid);
    const double angle=animation*3.1+at/30000.0;
    const Vec3 spin=frame.surface_right(mid)*std::cos(angle)+frame.forward*std::sin(angle);
    const Vec3 cross_axis=frame.surface_right(mid)*std::sin(angle)-frame.forward*std::cos(angle);
    for(const Vec3 axis:{spin,cross_axis}) {
      polygon(batch,camera,target_color,{center+up_axis*radius,center+axis*radius,
        center-up_axis*radius,center-axis*radius});
      polygon(batch,camera,road_dark,{center+up_axis*(radius*0.70),center+axis*(radius*0.70),
        center-up_axis*(radius*0.70),center-axis*(radius*0.70)});
      polygon(batch,camera,{1.0F,0.85F,0.98F,1.0F},{center+up_axis*(radius*0.42),center+axis*(radius*0.42),
        center-up_axis*(radius*0.42),center-axis*(radius*0.42)});
    }
    ring(batch,camera,center,camera.right,camera.up,radius*(1.18+0.08*std::sin(animation*7.0)),0.10,target_color,16);
  } else {
    const int count = std::max(1,static_cast<int>(std::ceil((right-left)/0.75)));
    for (int i=0;i<count;++i) {
      const double lo = std::lerp(left,right,static_cast<double>(i)/count);
      const double hi = std::lerp(left,right,static_cast<double>(i+1)/count);
      polygon(batch,camera,orange,{frame.surface(lo),frame.surface(hi),
                                      frame.surface(hi,1.35),frame.surface(lo,1.35)});
      polygon(batch,camera,road_dark,{frame.surface(lo,0.5),frame.surface(hi,0.5),
                                         frame.surface(hi,0.8),frame.surface(lo,0.8)});
    }
  }
}
struct ShipPose {
  Vec3 origin,right,up,forward;
  Vec3 at(double x,double y,double z) const { return origin+right*x+up*y+forward*z; }
};
ShipPose ship_pose(const simulation::Frame& frame,double lateral) {
  return {frame.surface(lateral),frame.surface_right(lateral),frame.surface_up(lateral),frame.forward};
}
void ship_part(MeshBatch& batch,const Camera& camera,const ShipPose& pose,int part) {
  const auto p=[&](double x,double y,double z) {return pose.at(x,y,z);};
  constexpr Color alloy{0.31F,0.58F,0.68F,1.0F};
  constexpr Color dark{0.09F,0.18F,0.26F,1.0F};
  if (part<2) { // swept lateral wing assemblies
    const double sign=part==0?-1.0:1.0;
    polygon(batch,camera,alloy,{p(sign*0.45,0.60,0.95),p(sign*1.92,0.40,-0.78),
      p(sign*1.65,0.32,-1.35),p(sign*0.48,0.50,-1.16)});
    polygon(batch,camera,dark,{p(sign*0.48,0.50,-1.16),p(sign*1.65,0.32,-1.35),
      p(sign*1.65,0.18,-1.12),p(sign*0.48,0.30,-1.02)});
    polygon(batch,camera,cyan,{p(sign*1.22,0.45,-0.28),p(sign*1.8,0.41,-0.76),
      p(sign*1.73,0.40,-0.91),p(sign*1.1,0.46,-0.38)});
  } else if (part<4) { // paired detachable engine nacelles
    const double side_sign=part==2?-1.0:1.0;
    const double x=side_sign*0.87;
    polygon(batch,camera,dark,{p(x-0.29,0.38,-1.52),p(x+0.29,0.38,-1.52),
      p(x+0.29,0.73,-1.52),p(x-0.29,0.73,-1.52)});
    polygon(batch,camera,alloy,{p(x-0.29,0.73,-1.52),p(x+0.29,0.73,-1.52),
      p(x+0.21,0.66,0.32),p(x-0.21,0.66,0.32)});
    polygon(batch,camera,cyan,{p(x-0.20,0.45,-1.57),p(x+0.20,0.45,-1.57),
      p(x+0.20,0.64,-1.57),p(x-0.20,0.64,-1.57)});
  } else if (part==4) { // nose fairing
    polygon(batch,camera,alloy,{p(-0.44,0.52,1.04),p(0.0,0.64,2.45),p(0.44,0.52,1.04),
      p(0.0,0.83,1.02)});
    polygon(batch,camera,cyan,{p(-0.18,0.66,1.45),p(0.0,0.65,2.35),
      p(0.18,0.66,1.45)});
  } else { // paired vertical stabilizers
    for (const double x:{-0.50,0.50}) {
      polygon(batch,camera,alloy,{p(x,0.68,-1.48),p(x,1.36,-1.16),p(x,0.75,-0.22)});
      polygon(batch,camera,cyan,{p(x,1.36,-1.16),p(x,1.12,-0.92),p(x,0.90,-1.25)});
    }
  }
}
void exhaust(MeshBatch& batch,const Camera& camera,const ShipPose& pose,
             double lateral,double z,double length,double animation,Color color) {
  const Vec3 nozzle=pose.at(lateral,0.54,z);
  const double pulse=0.88+0.12*std::sin(animation*43.0+lateral*12.0);
  const Vec3 end=nozzle-pose.forward*(length*pulse);
  const Vec3 x=pose.right*0.28,y=pose.up*0.20;
  polygon(batch,camera,color,{nozzle-x,nozzle+x,end});
  polygon(batch,camera,color,{nozzle-y,nozzle+y,end});
  const Vec3 core=nozzle-pose.forward*(length*0.58);
  polygon(batch,camera,{0.92F,0.99F,1.0F,1.0F},{nozzle-x*0.56,nozzle+x*0.56,core});
  polygon(batch,camera,{0.92F,0.99F,1.0F,1.0F},{nozzle-y*0.55,nozzle+y*0.55,core});
}
void player_ship(MeshBatch& batch,const Camera& camera,const ShipPose& pose,unsigned parts,int flash,double animation,double speed,bool boosting) {
  const auto p=[&](double x,double y,double z) {return pose.at(x,y,z);};
  const double plume=boosting ? 6.5 : 1.4+speed*0.003;
  const Color plume_color=boosting ? Color{0.28F,1.0F,0.51F,1.0F} : cyan;
  exhaust(batch,camera,pose,0.0,-1.5,plume,animation,plume_color);
  if ((parts&(1U<<2U))!=0) { exhaust(batch,camera,pose,-0.87,-1.57,plume*1.1,animation,plume_color); }
  if ((parts&(1U<<3U))!=0) { exhaust(batch,camera,pose,0.87,-1.57,plume*1.1,animation,plume_color); }
  // Structural fuselage, canopy, underside and visible engine exhaust. Frills are separate modules.
  for(int i=0;i<simulation::part_count;++i) {
    if ((parts&(1U<<static_cast<unsigned>(i)))!=0) { ship_part(batch,camera,pose,i); }
  }
  const Color hull_color=flash>0 ? Color{0.77F,0.35F,0.28F,1.0F} : Color{0.22F,0.49F,0.61F,1.0F};
  polygon(batch,camera,{0.07F,0.13F,0.20F,1.0F},{p(-0.53,0.35,-1.46),p(0.53,0.35,-1.46),
    p(0.43,0.44,1.22),p(-0.43,0.44,1.22)});
  polygon(batch,camera,hull_color,{p(-0.53,0.43,-1.46),p(-0.43,0.65,1.22),
    p(0.43,0.65,1.22),p(0.53,0.43,-1.46)});
  polygon(batch,camera,{0.23F,0.69F,0.82F,1.0F},{p(-0.40,0.68,-0.95),p(-0.24,0.96,0.72),
    p(0.24,0.96,0.72),p(0.40,0.68,-0.95)});
  polygon(batch,camera,{0.03F,0.15F,0.24F,1.0F},{p(-0.29,0.83,-0.52),p(-0.18,1.03,0.48),
    p(0.18,1.03,0.48),p(0.29,0.83,-0.52)});
  polygon(batch,camera,cyan,{p(-0.34,0.44,-1.50),p(0.34,0.44,-1.50),
    p(0.25,0.65,-1.50),p(-0.25,0.65,-1.50)});
}
void other_vehicle(MeshBatch& batch,const Camera& camera,const ShipPose& pose,
                   const simulation::VehicleSpec& spec,double animation) {
  const auto p=[&](double x,double y,double z) {return pose.at(x,y,z);};
  const double half=static_cast<double>(spec.half_width_mm)/1000.0;
  const bool traffic=spec.kind==simulation::VehicleKind::traffic;
  const Color body=traffic ? Color{0.80F,0.66F,0.24F,1.0F} : Color{0.73F,0.17F,0.22F,1.0F};
  const Color top=traffic ? Color{0.99F,0.86F,0.42F,1.0F} : Color{1.0F,0.39F,0.35F,1.0F};
  const Color lamp=traffic ? Color{1.0F,0.93F,0.28F,1.0F} : Color{1.0F,0.15F,0.22F,1.0F};
  const double front=traffic?2.4:2.0,back=traffic?-2.5:-1.4;
  exhaust(batch,camera,pose,0.0,back-0.1,traffic?2.0:3.4,animation,lamp);
  polygon(batch,camera,body,{p(-half,0.3,back),p(half,0.3,back),
    p(half,0.86,back),p(-half,0.86,back)});
  polygon(batch,camera,top,{p(-half,0.86,back),p(half,0.86,back),
    p(half*(traffic?0.85:0.20),0.72,front),p(-half*(traffic?0.85:0.20),0.72,front)});
  polygon(batch,camera,body,{p(-half,0.3,back),p(-half,0.86,back),
    p(-half*(traffic?0.85:0.20),0.72,front),p(-half*(traffic?0.85:0.20),0.3,front)});
  polygon(batch,camera,body,{p(half,0.3,back),p(half,0.86,back),
    p(half*(traffic?0.85:0.20),0.72,front),p(half*(traffic?0.85:0.20),0.3,front)});
  for(const double x:{-half*0.52,half*0.52}) {
    polygon(batch,camera,lamp,{p(x-0.18,0.42,back-0.02),p(x+0.18,0.42,back-0.02),
      p(x+0.18,0.65,back-0.02),p(x-0.18,0.65,back-0.02)});
  }
  if (traffic) {
    // Distinct raised cargo module and warning stripe, not an enemy target.
    polygon(batch,camera,road_dark,{p(-half*0.70,1.24,back+0.4),p(half*0.70,1.24,back+0.4),
      p(half*0.70,1.24,front-0.5),p(-half*0.70,1.24,front-0.5)});
    polygon(batch,camera,top,{p(-half*0.70,0.86,back+0.4),p(half*0.70,0.86,back+0.4),
      p(half*0.70,1.24,back+0.4),p(-half*0.70,1.24,back+0.4)});
    if (std::sin(animation*9.0)>0.0) {
      spark(batch,camera,p(0.0,1.63,back+0.6),0.30,lamp);
    }
  } else {
    // Moving red combat craft have visible swept wings and flashing targeting beacons.
    for(const double sign:{-1.0,1.0}) {
      polygon(batch,camera,body,{p(sign*half*0.65,0.70,0.7),p(sign*half*1.55,0.35,-1.15),
        p(sign*half*0.85,0.55,-1.45)});
      spark(batch,camera,p(sign*half*1.30,0.45,-1.15),0.20,lamp);
    }
  }
}

void hud_rect(SDL_Renderer* renderer,float x,float y,float w,float h,
              Uint8 r,Uint8 g,Uint8 b) {
  SDL_SetRenderDrawColor(renderer,r,g,b,255);
  const SDL_FRect rect{x,y,w,h};
  SDL_RenderFillRect(renderer,&rect);
}
void hud_text(SDL_Renderer* renderer,float x,float y,const char* value,
              Uint8 r=225,Uint8 g=243,Uint8 b=250) {
  SDL_SetRenderDrawColor(renderer,r,g,b,255);
  SDL_RenderDebugText(renderer,x,y,value);
}
void centered_text(SDL_Renderer* renderer,float x,float y,float width,
                   std::string value,Uint8 r=225,Uint8 g=243,Uint8 b=250) {
  const auto max_chars=static_cast<std::size_t>(std::max(0.0F,width/8.0F));
  if (value.size()>max_chars) { value.resize(max_chars); }
  hud_text(renderer,x+(width-static_cast<float>(value.size())*8.0F)*0.5F,y,value.c_str(),r,g,b);
}
// Sparse, emissive road tiles: a repeating outward arrow in each half of the road.
void fork_road_leds(MeshBatch& batch,const Camera& camera,const simulation::Track& road,
                    int start,int end,double animation) {
  constexpr int period=30000;
  constexpr int pitch=2000;
  for(int at=start;at<end;at+=pitch) {
    const int row=((road.length_mm()-at)/pitch)%(period/pitch);
    if (row>6) { continue; }
    const auto a=road.sample(static_cast<double>(at));
    const auto b=road.sample(static_cast<double>(std::min(at+1400,end)));
    if (a.sweep_radians>=0.6 || b.sweep_radians>=0.6) { continue; }
    const int column=3-std::abs(row-3);
    const double center=0.15+static_cast<double>(column)*0.077;
    const double pulse=0.35+0.65*(0.5+0.5*std::cos(animation*8.0-
      static_cast<double>(column)*1.0+static_cast<double>(at/period)*0.8));
    for(const int direction:{-1,1}) {
      const double x=static_cast<double>(direction)*center;
      const Color base=direction<0 ? orange : cyan;
      const float brightness=static_cast<float>(pulse);
      const Color lamp{base.r*brightness,base.g*brightness,base.b*brightness,1.0F};
      strip_v(batch,camera,lamp,a,b,(x-0.032)*a.width_m,(x+0.032)*a.width_m,
        (x-0.032)*b.width_m,(x+0.032)*b.width_m,0.085);
    }
  }
}

using LedGlyph=std::array<std::string_view,7>;
constexpr LedGlyph chevron{"...#.","..#..",".#...","#....",".#...","..#..","...#."};
constexpr LedGlyph clock_icon{".###.","#...#","#.#.#","#.###","#...#","#...#",".###."};
constexpr LedGlyph boost_icon{"...#.","..#..",".#...","#####","...#.","..#..",".#..."};
constexpr LedGlyph repair_icon{"..#..","..#..","..#..","#####","..#..","..#..","..#.."};
constexpr LedGlyph target_icon{"..#..",".###.","#...#","##.##","#...#",".###.","..#.."};
void led_glyph(SDL_Renderer* renderer,const LedGlyph& glyph,float x,float y,
               float pitch,bool mirror,Color color,float brightness) {
  const auto channel=[brightness](float value) {
    return static_cast<Uint8>(std::clamp(value*brightness,0.0F,1.0F)*255.0F);
  };
  for(std::size_t row=0;row<glyph.size();++row) {
    for(std::size_t col=0;col<glyph[row].size();++col) {
      if (glyph[row][col]!='#') { continue; }
      const auto point=mirror ? glyph[row].size()-1-col : col;
      hud_rect(renderer,x+static_cast<float>(point)*pitch,y+static_cast<float>(row)*pitch,
        pitch-0.65F,pitch-0.65F,channel(color.r),channel(color.g),channel(color.b));
    }
  }
}
int feature_count(const simulation::Route& route,simulation::FeatureKind kind) {
  return static_cast<int>(std::count_if(route.track.features().begin(),route.track.features().end(),
    [kind](const simulation::Feature& item) { return item.kind==kind; }));
}
int target_count(const simulation::Route& route) {
  return feature_count(route,simulation::FeatureKind::target)+static_cast<int>(
    std::count_if(route.vehicles.begin(),route.vehicles.end(),[](const simulation::VehicleSpec& item) {
      return item.kind==simulation::VehicleKind::hostile;
    }));
}
struct ForkBenefit { const LedGlyph* icon; std::string label; };
ForkBenefit fork_benefit(const simulation::Route& route,const simulation::Route& alternative) {
  using simulation::FeatureKind;
  const int length=route.track.length_mm()/1000;
  if (route.track.length_mm()<alternative.track.length_mm()) { return {&clock_icon,"SHORT "+std::to_string(length)+"M"}; }
  const int boosts=feature_count(route,FeatureKind::boost);
  const int repairs=feature_count(route,FeatureKind::repair);
  const int targets=target_count(route);
  if (boosts>feature_count(alternative,FeatureKind::boost)) { return {&boost_icon,std::to_string(boosts)+" BOOST"}; }
  if (repairs>feature_count(alternative,FeatureKind::repair)) { return {&repair_icon,std::to_string(repairs)+" REPAIR"}; }
  if (targets>target_count(alternative)) { return {&target_icon,std::to_string(targets)+" TARGET"}; }
  return {&clock_icon,std::to_string(length)+"M LEG"};
}
void fork_indicator(SDL_Renderer* renderer,const simulation::Route& route,
                    const simulation::Route& alternative,float x,float y,bool left_side,
                    bool highlighted,double animation) {
  const Color color=left_side ? orange : cyan;
  constexpr float pitch=3.0F;
  constexpr float arrow_spacing=21.0F;
  for(int i=0;i<3;++i) {
    const int order=left_side ? 2-i : i;
    const double pulse=0.5+0.5*std::cos(animation*9.0-static_cast<double>(order)*2.1);
    const float brightness=(highlighted ? 0.58F : 0.28F)+static_cast<float>(pulse)*
      (highlighted ? 0.42F : 0.62F);
    led_glyph(renderer,chevron,x+static_cast<float>(i)*arrow_spacing,y,pitch,!left_side,color,brightness);
  }
  const auto benefit=fork_benefit(route,alternative);
  led_glyph(renderer,*benefit.icon,x,y+26.0F,2.0F,false,color,1.0F);
  hud_text(renderer,x+14.0F,y+29.0F,benefit.label.c_str(),225,243,250);
}
void fork_hud(SDL_Renderer* renderer,const simulation::Course& course,const simulation::State& state,
              float screen_width) {
  const auto& route=course.route(state.route_id);
  const int remaining=route.track.length_mm()-state.distance_mm;
  if (state.phase!=simulation::Phase::racing || !route.fork() || remaining>650000 || screen_width<250.0F) {
    return;
  }
  const double animation=static_cast<double>(state.tick)/simulation::tick_rate;
  const bool choose=remaining<=400000 && !route.track.enclosed(state.distance_mm);
  const auto& left_route=course.route(route.left);
  const auto& right_route=course.route(route.right);
  constexpr float y=82.0F;
  fork_indicator(renderer,left_route,right_route,12.0F,y,true,choose && state.lateral_mm<0,animation);
  fork_indicator(renderer,right_route,left_route,screen_width-120.0F,y,false,
                 choose && state.lateral_mm>=0,animation);
}

}

Display::Display() {
  if (!SDL_Init(SDL_INIT_VIDEO | SDL_INIT_GAMEPAD)) { throw std::runtime_error(SDL_GetError()); }
  if (!SDL_CreateWindowAndRenderer("Velocity Null",1280,720,SDL_WINDOW_RESIZABLE,&window_,&renderer_)) {
    const std::runtime_error error(SDL_GetError());
    if (renderer_) { SDL_DestroyRenderer(renderer_); }
    if (window_) { SDL_DestroyWindow(window_); }
    SDL_Quit();
    throw error;
  }
  fullscreen_=SDL_SetWindowFullscreen(window_,true);
  SDL_SetRenderVSync(renderer_,1);
  connect_gamepad();
  if (SDL_InitSubSystem(SDL_INIT_AUDIO)) {
    SDL_AudioSpec spec{SDL_AUDIO_F32,1,48000};
    audio_=SDL_OpenAudioDeviceStream(SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK,&spec,nullptr,nullptr);
    if (audio_) { SDL_ResumeAudioStreamDevice(audio_); }
  }
}
Display::~Display() {
  if (audio_) { SDL_DestroyAudioStream(audio_); }
  if (gamepad_) { SDL_CloseGamepad(gamepad_); }
  SDL_DestroyRenderer(renderer_);
  SDL_DestroyWindow(window_);
  SDL_Quit();
}

void Display::connect_gamepad() {
  if (gamepad_) { return; }
  int count{};
  SDL_JoystickID* ids = SDL_GetGamepads(&count);
  if (ids) {
    for (int i=0; i<count && !gamepad_; ++i) {
      gamepad_ = SDL_OpenGamepad(ids[i]);
    }
    SDL_free(ids);
  }
  restart_held_ = gamepad_ && SDL_GetGamepadButton(gamepad_,SDL_GAMEPAD_BUTTON_START);
}

Controls Display::poll() {
  Controls controls;
  SDL_Event event;
  while (SDL_PollEvent(&event)) {
    if (event.type == SDL_EVENT_QUIT) { controls.quit = true; }
    if (event.type == SDL_EVENT_GAMEPAD_ADDED) { connect_gamepad(); }
    if (event.type == SDL_EVENT_GAMEPAD_REMOVED && gamepad_ &&
        event.gdevice.which == SDL_GetGamepadID(gamepad_)) {
      SDL_CloseGamepad(gamepad_);
      gamepad_ = nullptr;
      connect_gamepad();
    }
    if (event.type == SDL_EVENT_KEY_DOWN && !event.key.repeat) {
      if (event.key.scancode==SDL_SCANCODE_M) { muted_=!muted_; }
      if (event.key.scancode==SDL_SCANCODE_R) { controls.restart=true; }
      if (event.key.scancode==SDL_SCANCODE_F11 && SDL_SetWindowFullscreen(window_,!fullscreen_)) {
        fullscreen_=!fullscreen_;
      }
    }
  }
  const bool* keys = SDL_GetKeyboardState(nullptr);
  const bool left = keys[SDL_SCANCODE_LEFT] || keys[SDL_SCANCODE_A];
  const bool right = keys[SDL_SCANCODE_RIGHT] || keys[SDL_SCANCODE_D];
  controls.race = {(static_cast<int>(right)-static_cast<int>(left))*simulation::steering_max,
                   keys[SDL_SCANCODE_DOWN] || keys[SDL_SCANCODE_S] || keys[SDL_SCANCODE_SPACE],
                   keys[SDL_SCANCODE_J] || keys[SDL_SCANCODE_LCTRL]};
  if (gamepad_) {
    const bool pad_left = SDL_GetGamepadButton(gamepad_,SDL_GAMEPAD_BUTTON_DPAD_LEFT);
    const bool pad_right = SDL_GetGamepadButton(gamepad_,SDL_GAMEPAD_BUTTON_DPAD_RIGHT);
    const int dpad = (static_cast<int>(pad_right)-static_cast<int>(pad_left))*simulation::steering_max;
    if (!left && !right) {
      controls.race.steering = dpad != 0 ? dpad :
        steering_axis(SDL_GetGamepadAxis(gamepad_,SDL_GAMEPAD_AXIS_LEFTX));
    }
    controls.race.brake = controls.race.brake ||
      SDL_GetGamepadButton(gamepad_,SDL_GAMEPAD_BUTTON_EAST) ||
      SDL_GetGamepadAxis(gamepad_,SDL_GAMEPAD_AXIS_LEFT_TRIGGER)>8000;
    controls.race.fire=controls.race.fire ||
      SDL_GetGamepadButton(gamepad_,SDL_GAMEPAD_BUTTON_SOUTH) ||
      SDL_GetGamepadAxis(gamepad_,SDL_GAMEPAD_AXIS_RIGHT_TRIGGER)>8000;
    const bool start = SDL_GetGamepadButton(gamepad_,SDL_GAMEPAD_BUTTON_START);
    controls.restart = controls.restart || (start && !restart_held_);
    controls.quit = controls.quit || SDL_GetGamepadButton(gamepad_,SDL_GAMEPAD_BUTTON_BACK);
    restart_held_ = start;
  }
  controls.quit = controls.quit || keys[SDL_SCANCODE_ESCAPE];
  return controls;
}

void Display::update_audio(const simulation::State& state) {
  if (!audio_) { return; }
  constexpr int sample_rate=48000;
  constexpr double tau=2.0*std::numbers::pi;
  const auto cue=[this](double hz,double slide,int milliseconds) {
    cue_frequency_=hz;
    cue_slide_=slide;
    cue_duration_=milliseconds*48;
    cue_samples_=cue_duration_;
    cue_phase_=0.0;
  };
  if (state.tick<feedback_tick_) {
    audio_shots_=audio_damage_=audio_boosts_=audio_gates_=audio_count_=audio_seconds_=0;
    cue_samples_=0;
    SDL_ClearAudioStream(audio_);
  }
  const int count=(state.countdown_ticks+simulation::tick_rate-1)/simulation::tick_rate;
  const int seconds=(state.remaining_ticks+simulation::tick_rate-1)/simulation::tick_rate;
  if (state.phase!=audio_phase_ && state.phase==simulation::Phase::finished) { cue(660,440,350); }
  else if (state.phase!=audio_phase_ && (state.phase==simulation::Phase::timed_out ||
                                        state.phase==simulation::Phase::wrecked)) { cue(220,-150,400); }
  else if (state.phase==simulation::Phase::countdown && count!=audio_count_) { cue(440,0,110); }
  else if (audio_phase_==simulation::Phase::countdown && state.phase==simulation::Phase::racing) { cue(880,220,180); }
  else if (state.damage_taken>audio_damage_) { cue(95,-60,180); }
  else if (state.checkpoints>audio_gates_) { cue(680,500,220); }
  else if (state.boosts>audio_boosts_) { cue(170,500,240); }
  else if (state.shots>audio_shots_) { cue(980,-700,75); }
  else if (state.timed && state.phase==simulation::Phase::racing && seconds<=5 && seconds!=audio_seconds_) { cue(330,0,100); }
  audio_phase_=state.phase;
  audio_shots_=state.shots;
  audio_damage_=state.damage_taken;
  audio_boosts_=state.boosts;
  audio_gates_=state.checkpoints;
  audio_count_=count;
  audio_seconds_=seconds;
  int queued=SDL_GetAudioStreamQueued(audio_);
  if (queued<0) { return; }
  std::array<float,512> samples{};
  while (queued<static_cast<int>(sizeof(samples)*4)) {
    for (auto& sample:samples) {
      const double speed=state.phase==simulation::Phase::racing ? state.speed_mm_per_tick : 0.0;
      engine_phase_=std::fmod(engine_phase_+tau*(48.0+speed*0.11)/sample_rate,tau);
      const double engine=speed>0 ? 0.045*std::sin(engine_phase_)+0.025*std::sin(engine_phase_*2.0) : 0.0;
      double signal=0.0;
      if (cue_samples_>0) {
        const double envelope=static_cast<double>(cue_samples_)/cue_duration_;
        const double hz=cue_frequency_+cue_slide_*(1.0-envelope);
        cue_phase_=std::fmod(cue_phase_+tau*hz/sample_rate,tau);
        signal=0.13*envelope*std::sin(cue_phase_);
        --cue_samples_;
      }
      sample=muted_?0.0F:static_cast<float>(engine+signal);
    }
    if (!SDL_PutAudioStreamData(audio_,samples.data(),static_cast<int>(sizeof(samples)))) { break; }
    queued+=static_cast<int>(sizeof(samples));
  }
}

void Display::draw(const simulation::Course& course,const simulation::State& state,
                   simulation::RenderPosition position) {
  update_audio(state);
  if (state.tick<feedback_tick_) {
    feedback_damage_=0;
    feedback_boosts_=0;
  }
  if (gamepad_) {
    if (state.damage_taken>feedback_damage_) {
      SDL_RumbleGamepad(gamepad_,46000,32000,180);
    } else if (state.boosts>feedback_boosts_) {
      SDL_RumbleGamepad(gamepad_,12000,28000,100);
    }
  }
  feedback_tick_=state.tick;
  feedback_damage_=state.damage_taken;
  feedback_boosts_=state.boosts;
  const auto& active=course.route(position.route_id);
  const auto& track=active.track;
  const double animation=static_cast<double>(state.tick)/simulation::tick_rate;
  const double distance_mm=position.distance_mm;
  const double lateral_mm=position.lateral_mm;
  int width{}, height{};
  if (!SDL_GetRenderOutputSize(renderer_,&width,&height) || width <= 0 || height <= 0) { return; }
  const auto frame = track.sample(distance_mm);
  const double lateral = lateral_mm/1000.0;
  const double closure = std::clamp(frame.sweep_radians/3.141592653589793,0.0,1.0);
  const double camera_lateral = lateral;
  const double camera_height = std::lerp(3.6,std::min(2.0,frame.width_m/10.0),closure);
  const double camera_back = std::lerp(7.6,5.8,closure);
  const Vec3 eye = frame.surface(camera_lateral,camera_height)-frame.forward*camera_back;
  const auto ahead = track.sample(distance_mm+std::lerp(18000.0,10000.0,closure));
  const Vec3 lookahead = ahead.surface(lateral*std::lerp(0.35,1.0,closure),0.5);
  const Vec3 local_aim = frame.surface(lateral,0.5)+frame.forward*10.0;
  const double junction = active.fork() ?
      std::clamp(1.0-(static_cast<double>(track.length_mm())-distance_mm)/25000.0,0.0,1.0) :
      (active.parent>=0 ? std::clamp(1.0-distance_mm/25000.0,0.0,1.0) : 0.0);
  const double local_weight=std::max(closure,junction);
  const Vec3 aim = lookahead*(1.0-local_weight)+local_aim*local_weight;
  const Vec3 forward = normal(aim-eye);
  const Vec3 right = normal(cross(frame.surface_up(camera_lateral),forward));
  const Vec3 up = cross(forward,right);
  const Camera camera{eye,right,up,forward,static_cast<double>(width),
                      static_cast<double>(height),static_cast<double>(height)*0.90};

  const auto zone=palette(active.theme);
  SDL_SetRenderDrawColor(renderer_,zone.sky_r,zone.sky_g,zone.sky_b,255);
  SDL_RenderClear(renderer_);
  const float w = static_cast<float>(width);
  const float h = static_cast<float>(height);
  for (int i=0;i<12;++i) {
    SDL_SetRenderDrawColor(renderer_,static_cast<Uint8>(zone.sky_r+i),static_cast<Uint8>(zone.sky_g+8+i*2),static_cast<Uint8>(zone.sky_b+12+i*2),255);
    const SDL_FRect band{0.0F,h*0.45F+h*0.55F*static_cast<float>(i)/12.0F,w,h*0.55F/12.0F+1.0F};
    SDL_RenderFillRect(renderer_,&band);
  }

  // A distant industrial silhouette and animated slatted atmospheric lights give open sectors depth.
  const double heading=std::atan2(frame.forward.x,frame.forward.z);
  for(int i=0;i<30;++i) {
    const double offset=std::fmod(static_cast<double>(i)*0.083-heading*0.23+8.0,1.0);
    const float x=static_cast<float>(offset)*w;
    const float tower_h=h*(0.025F+0.012F*static_cast<float>((i*13)%11));
    const float tower_w=w*(0.012F+0.006F*static_cast<float>(i%3));
    const SDL_FRect tower{x,h*0.53F-tower_h,tower_w,tower_h};
    SDL_SetRenderDrawColor(renderer_,static_cast<Uint8>(zone.sky_r/2),static_cast<Uint8>(zone.sky_g/2),
                           static_cast<Uint8>(zone.sky_b/2),255);
    SDL_RenderFillRect(renderer_,&tower);
    if(std::sin(animation*1.5+i)>0.3) {
      const SDL_FRect lamp{x+tower_w*0.43F,tower.y+3.0F,3.0F,3.0F};
      SDL_SetRenderDrawColor(renderer_,180,211,228,255);
      SDL_RenderFillRect(renderer_,&lamp);
    }
  }

  MeshBatch batch;
  constexpr int spacing=4000;
  struct Patch { const simulation::Route* route; int start,end; double depth; };
  std::vector<Patch> patches;
  const int total=active.start_mm+static_cast<int>(distance_mm);
  for(const auto& route:course.routes()) {
    const int near=total-route.start_mm-12000;
    const int far=total-route.start_mm+420000;
    if (far<=0 || near>=route.track.length_mm()) { continue; }
    const int first=std::max(0,near/spacing*spacing);
    const int last=std::min(route.track.length_mm(),((far+spacing-1)/spacing)*spacing);
    for(int start=first;start<last;start+=spacing) {
      const int end=std::min(start+spacing,last);
      const auto middle=route.track.sample(static_cast<double>(start+end)*0.5);
      patches.push_back({&route,start,end,dot(middle.center-camera.eye,camera.forward)});
    }
  }
  // Stable far-to-near ordering across the diverging roads as well as within each road.
  std::stable_sort(patches.begin(),patches.end(),[](const Patch& a,const Patch& b) {
    return a.depth>b.depth;
  });
  for(const auto& patch:patches) {
    const auto& road=patch.route->track;
    const int start=patch.start,end=patch.end;
    const auto a=road.sample(static_cast<double>(start));
    const auto b=road.sample(static_cast<double>(end));
    const double half=a.width_m*0.5,half_b=b.width_m*0.5;
    const auto patch_palette=palette(patch.route->theme);
    const Color edge_color=patch.route->parent<0 ? patch_palette.accent : (patch.route->offset_mm<0 ? orange : cyan);
    strip_v(batch,camera,(start/spacing)%2==0 ? patch_palette.dark : patch_palette.light,a,b,-half,half,-half_b,half_b);
    if (a.sweep_radians<3.0 && b.sweep_radians<3.0 &&
        (patch.route->parent<0 || start>=12000)) {
      strip_v(batch,camera,patch_palette.structure,a,b,-half-0.40,-half,-half_b-0.40,-half_b);
      strip_v(batch,camera,patch_palette.structure,a,b,half,half+0.40,half_b,half_b+0.40);
    }
    strip_v(batch,camera,edge_color,a,b,-half,-half+0.12,-half_b,-half_b+0.12,0.055);
    strip_v(batch,camera,edge_color,a,b,half-0.12,half,half_b-0.12,half_b,0.055);
    if ((start/spacing)%3==0) {
      strip_v(batch,camera,side,a,b,-half/3.0-0.035,-half/3.0+0.035,-half_b/3.0-0.035,-half_b/3.0+0.035,0.025);
      strip_v(batch,camera,side,a,b,half/3.0-0.035,half/3.0+0.035,half_b/3.0-0.035,half_b/3.0+0.035,0.025);
    }
    if (a.sweep_radians>=0.6 && start%24000==0) {
      const auto rib = road.sample(static_cast<double>(std::min(start+350,end)));
      strip_v(batch,camera,patch_palette.structure,a,rib,-half,half,-rib.width_m*0.5,rib.width_m*0.5,0.05);
      const auto lip=road.sample(static_cast<double>(std::min(start+680,end)));
      strip_v(batch,camera,patch_palette.accent,rib,lip,-rib.width_m*0.5,rib.width_m*0.5,
        -lip.width_m*0.5,lip.width_m*0.5,0.055);
    }
    // Industrial portals at 48 m intervals, drawn from the same banked frame.
    if (start%48000==0 && a.sweep_radians<0.6 && (patch.route->parent<0 || start>0)) {
      for (const double x : {-half,half}) {
        polygon(batch,camera,patch_palette.structure,{a.surface(x-0.28),a.surface(x+0.28),
                                       a.surface(x+0.28,6.0),a.surface(x-0.28,6.0)});
      }
      polygon(batch,camera,edge_color,{a.surface(-half,5.7),a.surface(half,5.7),
                                     a.surface(half,6.0),a.surface(-half,6.0)});
    }
    if (patch.route->fork() && road.length_mm()-start<=350000) {
      // Color-coded route guidance, with both lanes meeting their branch surface exactly.
      strip_v(batch,camera,orange,a,b,-half+0.5,-half+0.72,-half_b+0.5,-half_b+0.72,0.075);
      strip_v(batch,camera,cyan,a,b,half-0.72,half-0.5,half_b-0.72,half_b-0.5,0.075);
      if ((start/spacing)%2==0) {
        strip(batch,camera,side,a,b,-0.09,0.09,0.04);
      }
      fork_road_leds(batch,camera,road,start,end,animation);
    }
    if (end==road.length_mm()) {
      const auto marker=road.sample(static_cast<double>(end-1000));
      if (patch.route->fork()) {
        strip_v(batch,camera,orange,marker,b,-marker.width_m*0.5,0.0,-half_b,0.0,0.06);
        strip_v(batch,camera,cyan,marker,b,0.0,marker.width_m*0.5,0.0,half_b,0.06);
      } else {
        strip_v(batch,camera,boost_color,marker,b,-marker.width_m*0.5,marker.width_m*0.5,-half_b,half_b,0.03);
      }
    }
  }

  struct FeatureDraw { const simulation::Route* route; const simulation::Feature* item; double depth; };
  std::vector<FeatureDraw> visible_features;
  for(const auto& route:course.routes()) {
    int feature_index=0;
    for(const auto& item:route.track.features()) {
      const int id=route.feature_offset+feature_index++;
      const int relative=route.start_mm+item.distance_mm-total;
      if(state.feature_destroyed(id) || relative<-16000 || relative>420000) { continue; }
      const auto f=route.track.sample(static_cast<double>(item.distance_mm));
      visible_features.push_back({&route,&item,dot(f.center-camera.eye,camera.forward)});
    }
  }
  std::stable_sort(visible_features.begin(),visible_features.end(),[](const FeatureDraw& a,const FeatureDraw& b) {
    return a.depth>b.depth;
  });
  for(const auto& item:visible_features) { feature(batch,camera,item.route->track,*item.item,animation); }

  if (state.timed) {
    for (const auto& route:course.routes()) {
      for (const auto& checkpoint:route.checkpoints) {
        const int relative=route.start_mm+checkpoint.distance_mm-total;
        if (relative<-10000 || relative>420000) { continue; }
        const auto gate=route.track.sample(static_cast<double>(checkpoint.distance_mm));
        const auto before=route.track.sample(static_cast<double>(checkpoint.distance_mm-1800));
        const double half=gate.width_m*0.5;
        const Color light{0.25F,1.0F,0.72F,1.0F};
        // Full-width surface-following gate works in open and enclosed terrain.
        for (int i=0;i<24;++i) {
          const double lo=std::lerp(-half,half,static_cast<double>(i)/24.0);
          const double hi=std::lerp(-half,half,static_cast<double>(i+1)/24.0);
          const bool lit=(i+static_cast<int>(animation*10.0))%4<2;
          strip(batch,camera,lit ? light : road_dark,before,gate,lo,hi,0.09);
          if (lit) {
            polygon(batch,camera,light,{gate.surface(lo,0.12),gate.surface(hi,0.12),
              gate.surface(hi,1.0),gate.surface(lo,1.0)});
          }
        }
      }
    }
  }

  struct VehicleDraw { const simulation::VehicleSpec* spec; ShipPose pose; double depth; };
  std::vector<VehicleDraw> moving;
  for(const auto& route:course.routes()) {
    for(std::size_t i=0;i<route.vehicles.size();++i) {
      const auto& actor=state.vehicles[static_cast<std::size_t>(route.vehicle_offset)+i];
      if (actor.phase!=simulation::VehiclePhase::active) { continue; }
      const int relative=route.start_mm+actor.distance_mm-total;
      if (relative < -16000 || relative > 420000) { continue; }
      auto pose=ship_pose(route.track.sample(static_cast<double>(actor.distance_mm)),
                                static_cast<double>(actor.lateral_mm)/1000.0);
      pose.origin=pose.origin+pose.up*(0.20+0.17*std::sin(animation*5.0+static_cast<double>(i)));
      moving.push_back({&route.vehicles[i],pose,dot(pose.origin-camera.eye,camera.forward)});
      if (&route==&active && actor.warning_ticks>0) {
        const double aim_x=static_cast<double>(actor.aim_lateral_mm)/1000.0;
        const Color warning=actor.warning_ticks<18 ? orange : Color{0.8F,0.35F,0.06F,1.0F};
        for(int at=static_cast<int>(distance_mm)+4000;at<actor.distance_mm;at+=6000) {
          const auto a=track.sample(static_cast<double>(at));
          const auto b=track.sample(static_cast<double>(std::min(at+2200,actor.distance_mm)));
          strip(batch,camera,warning,a,b,aim_x-1.1,aim_x-0.88,0.07);
          strip(batch,camera,warning,a,b,aim_x+0.88,aim_x+1.1,0.07);
        }
      }
    }
  }
  std::stable_sort(moving.begin(),moving.end(),[](const VehicleDraw& a,const VehicleDraw& b) {
    return a.depth>b.depth;
  });
  for(const auto& vehicle:moving) { other_vehicle(batch,camera,vehicle.pose,*vehicle.spec,animation); }

  if (state.beam_ticks>0 && state.route_id==position.route_id &&
      static_cast<double>(state.beam_end_mm)>distance_mm+1800.0) {
    const double beam_x=static_cast<double>(state.beam_lateral_mm)/1000.0;
    const Color beam_color=state.beam_hit ? Color{1.0F,0.76F,0.25F,1.0F} :
                                          Color{0.43F,0.95F,1.0F,1.0F};
    const int beam_start=static_cast<int>(distance_mm)+1800;
    for (int start=beam_start;start<state.beam_end_mm;start+=4000) {
      const auto a=track.sample(static_cast<double>(start));
      const auto b=track.sample(static_cast<double>(std::min(start+4000,state.beam_end_mm)));
      strip(batch,camera,beam_color,a,b,beam_x-0.23,beam_x+0.23,0.75);
      polygon(batch,camera,beam_color,{a.surface(beam_x,0.52),a.surface(beam_x,1.02),
        b.surface(beam_x,1.02),b.surface(beam_x,0.52)});
      strip(batch,camera,{0.96F,1.0F,1.0F,1.0F},a,b,beam_x-0.065,beam_x+0.065,0.82);
    }
    if (state.beam_hit) {
      const auto impact=track.sample(static_cast<double>(state.beam_end_mm));
      polygon(batch,camera,beam_color,{impact.surface(beam_x,1.55),
        impact.surface(beam_x+0.55,0.75),impact.surface(beam_x,0.05),
        impact.surface(beam_x-0.55,0.75)});
    }
  }

  // Detached parts retain the authored shape and fly away from the impact frame.
  for(int i=0;i<simulation::part_count;++i) {
    const auto& debris=state.debris[static_cast<std::size_t>(i)];
    if (debris.tick==0 || state.tick-debris.tick>95) { continue; }
    const auto& debris_track=course.route(debris.route_id).track;
    auto pose=ship_pose(debris_track.sample(static_cast<double>(debris.distance_mm)),
                        static_cast<double>(debris.lateral_mm)/1000.0);
    const double age=static_cast<double>(state.tick-debris.tick)/simulation::tick_rate;
    const double sign=i%2==0 ? -1.0 : 1.0;
    pose.origin=pose.origin+pose.right*(sign*age*7.0)+pose.up*(age*2.2)-pose.forward*(age*8.0);
    const Vec3 r=pose.right;
    const Vec3 u=pose.up;
    pose.right=r*std::cos(age*9.0)+u*std::sin(age*9.0);
    pose.up=u*std::cos(age*9.0)-r*std::sin(age*9.0);
    ship_part(batch,camera,pose,i);
  }
  for(const auto& effect:state.effects) { draw_effect(batch,camera,course,state,effect); }
  auto pose=ship_pose(frame,lateral);
  pose.origin=pose.origin+pose.up*(0.18+0.13*std::sin(animation*8.0));
  const double roll=-static_cast<double>(state.lateral_velocity)*0.0016;
  const Vec3 base_right=pose.right,base_up=pose.up;
  pose.right=(base_right*std::cos(roll)+base_up*std::sin(roll))*1.12;
  pose.up=base_up*std::cos(roll)-base_right*std::sin(roll);
  pose.forward=pose.forward*1.10;
  player_ship(batch,camera,pose,state.parts,state.damage_flash,animation,
              static_cast<double>(state.speed_mm_per_tick),state.boost_ticks>0);
  if(state.beam_ticks>0) {
    const Vec3 muzzle=pose.at(0.0,0.75,2.2);
    ring(batch,camera,muzzle,camera.right,camera.up,0.75,0.24,cyan,12);
    spark(batch,camera,muzzle,0.42,{0.96F,1.0F,1.0F,1.0F});
  }

  batch.draw(renderer_);
  if(state.boost_ticks>0) {
    SDL_SetRenderDrawColor(renderer_,104,245,169,255);
    for(int i=0;i<18;++i) {
      const double p=std::fmod(animation*2.2+static_cast<double>(i)/18.0,1.0);
      const double angle=static_cast<double>(i)*2.399963;
      const float dx=static_cast<float>(std::cos(angle))*w*0.60F;
      const float dy=static_cast<float>(std::sin(angle))*h*0.60F;
      const float f=static_cast<float>(p);
      SDL_RenderLine(renderer_,w*0.5F+dx*f,h*0.47F+dy*f,
                     w*0.5F+dx*(f+0.10F),h*0.47F+dy*(f+0.10F));
    }
  }
  SDL_SetRenderDrawColor(renderer_,225,243,250,255);
  SDL_SetRenderScale(renderer_,2.0F,2.0F);
  std::array<char,128> line{};
  const auto& current_route=course.route(state.route_id);
  std::snprintf(line.data(),line.size(),"VELOCITY NULL / %.*s",
    static_cast<int>(current_route.name.size()),current_route.name.data());
  SDL_RenderDebugText(renderer_,12.0F,12.0F,line.data());
  const double kmh = static_cast<double>(state.speed_mm_per_tick)*0.432;
  std::snprintf(line.data(),line.size(),"%03.0f KM/H  |  %04d M TOTAL  |  %03d M TO %s",kmh,
                state.total_distance_mm/1000,(current_route.track.length_mm()-state.distance_mm)/1000,
                current_route.fork() ? "FORK" : "FINISH");
  SDL_RenderDebugText(renderer_,12.0F,26.0F,line.data());
  std::snprintf(line.data(),line.size(),"BOOST %d  |  IMPACTS %d  |  %05.1f S",
                state.boosts,state.impacts,static_cast<double>(state.elapsed_ticks)/simulation::tick_rate);
  SDL_RenderDebugText(renderer_,12.0F,40.0F,line.data());
  std::snprintf(line.data(),line.size(),"SCORE %06d  |  COMBO X%d  |  HITS %d",
                state.score,std::max(1,state.combo),state.hits);
  hud_text(renderer_,12.0F,54.0F,line.data(),255,225,135);
  if (state.phase==simulation::Phase::racing) {
    const auto contact=simulation::pulse_contact(current_route,state);
    const bool traffic=contact.kind==simulation::ContactKind::traffic;
    const bool lock=contact.kind==simulation::ContactKind::hostile ||
                    contact.kind==simulation::ContactKind::feature;
    const std::string status=traffic ? "INVULNERABLE TRAFFIC - DODGE" :
      (lock ? "TARGET IN RANGE / FIRE" : (state.fire_cooldown>0 ? "PULSE RECHARGING" : "PULSE READY / 80 M RANGE"));
    centered_text(renderer_,0.0F,h*0.5F-32.0F,w*0.5F,status,
                  (traffic||lock) ? 255 : 115,(traffic||lock) ? 162 : 225,(traffic||lock) ? 64 : 245);
  }
  const float logical_width=w*0.5F;
  if (logical_width>=540.0F) {
    const float x=logical_width-152.0F;
    std::snprintf(line.data(),line.size(),"SHIELD %03d",state.shield);
    hud_text(renderer_,x,12.0F,line.data(),94,222,255);
    hud_rect(renderer_,x,24.0F,140.0F,4.0F,20,39,51);
    hud_rect(renderer_,x,24.0F,140.0F*static_cast<float>(state.shield)/100.0F,4.0F,94,222,255);
    std::snprintf(line.data(),line.size(),"HULL %03d / %d PARTS",state.hull,std::popcount(state.parts));
    hud_text(renderer_,x,34.0F,line.data(),255,181,110);
    hud_rect(renderer_,x,46.0F,140.0F,4.0F,53,28,23);
    hud_rect(renderer_,x,46.0F,140.0F*static_cast<float>(state.hull)/100.0F,4.0F,255,181,110);
  } else {
    std::snprintf(line.data(),line.size(),"SHIELD %d / HULL %d",state.shield,state.hull);
    hud_text(renderer_,12.0F,66.0F,line.data(),255,181,110);
  }
  bool threatened=false;
  for (std::size_t i=0;i<current_route.vehicles.size();++i) {
    const auto& actor=state.vehicles[static_cast<std::size_t>(current_route.vehicle_offset)+i];
    threatened=threatened || (actor.phase==simulation::VehiclePhase::active && actor.warning_ticks>0);
  }
  if (threatened && state.phase==simulation::Phase::racing) {
    centered_text(renderer_,0.0F,h*0.5F-48.0F,logical_width,"INCOMING FIRE - CHANGE LANE",255,92,60);
  }
  fork_hud(renderer_,course,state,w*0.5F);
  if (state.boost_ticks>0) {
    SDL_SetRenderDrawColor(renderer_,80,255,160,255);
    SDL_RenderDebugText(renderer_,12.0F,66.0F,"BOOST ACTIVE");
  }
  if (state.timed || state.phase==simulation::Phase::countdown) {
    const float timer_y=logical_width>=800.0F ? 12.0F : 72.0F;
    std::snprintf(line.data(),line.size(),"TIME %05.1f",
                  static_cast<double>(state.remaining_ticks)/simulation::tick_rate);
    const bool low=state.remaining_ticks<=5*simulation::tick_rate;
    centered_text(renderer_,0.0F,timer_y,logical_width,line.data(),low?255:90,low?85:255,low?55:178);
    if (state.checkpoint_flash>0) {
      std::snprintf(line.data(),line.size(),"CHECKPOINT +%.1f S",
                    static_cast<double>(state.extension_ticks)/simulation::tick_rate);
      centered_text(renderer_,0.0F,timer_y+14.0F,logical_width,line.data(),90,255,178);
    }
  }
  if (state.phase==simulation::Phase::countdown) {
    SDL_SetRenderScale(renderer_,5.0F,5.0F);
    const auto count=(state.countdown_ticks+simulation::tick_rate-1)/simulation::tick_rate;
    std::snprintf(line.data(),line.size(),"%d",count);
    centered_text(renderer_,0.0F,h/5.0F*0.30F,w/5.0F,line.data(),90,255,178);
    SDL_SetRenderScale(renderer_,2.0F,2.0F);
  } else if (state.phase!=simulation::Phase::racing) {
    const char* result=state.phase==simulation::Phase::finished ? "COURSE COMPLETE" :
      (state.phase==simulation::Phase::timed_out ? "TIME EXPIRED" : "CRAFT WRECKED");
    const auto grade=simulation::finish_grade(state);
    constexpr std::array grade_names{"-", "C", "B", "A", "S"};
    const float panel_width=std::min(logical_width-16.0F,360.0F);
    const float panel_x=(logical_width-panel_width)*0.5F;
    const float panel_y=std::max(100.0F,h*0.5F*0.30F);
    hud_rect(renderer_,panel_x,panel_y,panel_width,104.0F,12,22,31);
    centered_text(renderer_,panel_x,panel_y+8.0F,panel_width,result,120,245,180);
    std::snprintf(line.data(),line.size(),"GRADE %s   SCORE %d",grade_names[static_cast<std::size_t>(grade)],state.score);
    centered_text(renderer_,panel_x,panel_y+24.0F,panel_width,line.data());
    std::snprintf(line.data(),line.size(),"%05.1f S  |  %d GATES  |  %d DAMAGE",
                  static_cast<double>(state.elapsed_ticks)/simulation::tick_rate,state.checkpoints,state.damage_taken);
    centered_text(renderer_,panel_x,panel_y+40.0F,panel_width,line.data());
    std::snprintf(line.data(),line.size(),"%d/%d HITS  |  %d BOOSTS  |  %d IMPACTS",
                  state.hits,state.shots,state.boosts,state.impacts);
    centered_text(renderer_,panel_x,panel_y+56.0F,panel_width,line.data());
    centered_text(renderer_,panel_x,panel_y+82.0F,panel_width,"R / START TO RETRY",255,225,135);
  }
  SDL_SetRenderDrawColor(renderer_,225,243,250,255);
  SDL_RenderDebugText(renderer_,12.0F,h*0.5F-16.0F,gamepad_
    ? "STICK STEER | RT / SOUTH FIRE | LT BRAKE | START RESTART | M MUTE"
    : "A/D STEER | J FIRE | SPACE BRAKE | R RESTART | F11 WINDOW | M MUTE | ESC QUIT");
  SDL_SetRenderScale(renderer_,1.0F,1.0F);
  SDL_RenderPresent(renderer_);
}
}
