#include "null_velocity/presentation.hpp"

#include <SDL3/SDL.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <stdexcept>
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
constexpr Color boost_color{0.14F,0.95F,0.56F,1.0F};

// Clip polygons against the camera near plane before perspective projection.
void polygon(SDL_Renderer* renderer, const Camera& camera, Color color,
             std::initializer_list<Vec3> world) {
  constexpr double near = 0.8;
  std::vector<Vec3> clipped;
  Vec3 previous = camera.to_view(*(world.end()-1));
  for (const auto p : world) {
    const Vec3 current = camera.to_view(p);
    if ((previous.z >= near) != (current.z >= near)) {
      const double t = (near-previous.z)/(current.z-previous.z);
      clipped.push_back(previous+(current-previous)*t);
    }
    if (current.z >= near) { clipped.push_back(current); }
    previous = current;
  }
  if (clipped.size() < 3) { return; }
  std::vector<SDL_Vertex> vertices;
  for (const auto p : clipped) {
    const auto x = static_cast<float>(camera.width*0.5+camera.focal*p.x/p.z);
    const auto y = static_cast<float>(camera.height*0.47-camera.focal*p.y/p.z);
    vertices.push_back({{x,y},color,{0.0F,0.0F}});
  }
  std::vector<int> indices;
  for (std::size_t i=1; i+1<vertices.size(); ++i) {
    indices.insert(indices.end(),{0,static_cast<int>(i),static_cast<int>(i+1)});
  }
  SDL_RenderGeometry(renderer,nullptr,vertices.data(),static_cast<int>(vertices.size()),
                     indices.data(),static_cast<int>(indices.size()));
}

void strip(SDL_Renderer* renderer, const Camera& camera, Color color,
           const simulation::Frame& a, const simulation::Frame& b,
           double left, double right, double height = 0.0) {
  polygon(renderer,camera,color,{a.surface(left,height),a.surface(right,height),
                                  b.surface(right,height),b.surface(left,height)});
}
void feature(SDL_Renderer* renderer, const Camera& camera,
             const simulation::Track& track, const simulation::Feature& item) {
  const double at = static_cast<double>(item.distance_mm);
  const double left = static_cast<double>(item.lateral_mm-item.half_width_mm)/1000.0;
  const double right = static_cast<double>(item.lateral_mm+item.half_width_mm)/1000.0;
  const auto frame = track.sample(at);
  if (item.kind == simulation::FeatureKind::boost) {
    const auto back = track.sample(at-1800.0);
    strip(renderer,camera,boost_color,back,frame,left,right,0.045);
    const double mid = (left+right)*0.5;
    polygon(renderer,camera,road_dark,{back.surface(left+0.2,0.06),back.surface(right-0.2,0.06),
                                       frame.surface(mid,0.06)});
  } else {
    polygon(renderer,camera,orange,{frame.surface(left),frame.surface(right),
                                    frame.surface(right,1.35),frame.surface(left,1.35)});
    polygon(renderer,camera,road_dark,{frame.surface(left,0.5),frame.surface(right,0.5),
                                       frame.surface(right,0.8),frame.surface(left,0.8)});
  }
}
}

Display::Display() {
  if (!SDL_Init(SDL_INIT_VIDEO)) { throw std::runtime_error(SDL_GetError()); }
  if (!SDL_CreateWindowAndRenderer("Velocity Null",1280,720,SDL_WINDOW_RESIZABLE,&window_,&renderer_)) {
    const std::runtime_error error(SDL_GetError());
    if (renderer_) { SDL_DestroyRenderer(renderer_); }
    if (window_) { SDL_DestroyWindow(window_); }
    SDL_Quit();
    throw error;
  }
  SDL_SetRenderVSync(renderer_,1);
}
Display::~Display() {
  SDL_DestroyRenderer(renderer_);
  SDL_DestroyWindow(window_);
  SDL_Quit();
}

Controls Display::poll() {
  Controls controls;
  SDL_Event event;
  while (SDL_PollEvent(&event)) {
    if (event.type == SDL_EVENT_QUIT) { controls.quit = true; }
    if (event.type == SDL_EVENT_KEY_DOWN && !event.key.repeat &&
        event.key.scancode == SDL_SCANCODE_R) { controls.restart = true; }
  }
  const bool* keys = SDL_GetKeyboardState(nullptr);
  const bool left = keys[SDL_SCANCODE_LEFT] || keys[SDL_SCANCODE_A];
  const bool right = keys[SDL_SCANCODE_RIGHT] || keys[SDL_SCANCODE_D];
  controls.race = {static_cast<int>(right)-static_cast<int>(left),
                   keys[SDL_SCANCODE_DOWN] || keys[SDL_SCANCODE_S] || keys[SDL_SCANCODE_SPACE]};
  controls.quit = controls.quit || keys[SDL_SCANCODE_ESCAPE];
  return controls;
}

void Display::draw(const simulation::Track& track, const simulation::State& state,
                   double distance_mm, double lateral_mm) {
  int width{}, height{};
  if (!SDL_GetRenderOutputSize(renderer_,&width,&height) || width <= 0 || height <= 0) { return; }
  const auto frame = track.sample(distance_mm);
  const double lateral = lateral_mm/1000.0;
  const Vec3 eye = frame.surface(lateral*0.60,4.1)-frame.forward*9.0;
  const Vec3 aim = track.sample(distance_mm+18000.0).surface(lateral*0.35,0.5);
  const Vec3 forward = normal(aim-eye);
  const Vec3 right = normal(cross(frame.up,forward));
  const Vec3 up = cross(forward,right);
  const Camera camera{eye,right,up,forward,static_cast<double>(width),
                      static_cast<double>(height),static_cast<double>(height)*0.90};

  SDL_SetRenderDrawColor(renderer_,8,13,26,255);
  SDL_RenderClear(renderer_);
  const float w = static_cast<float>(width);
  const float h = static_cast<float>(height);
  for (int i=0;i<12;++i) {
    const auto shade = static_cast<Uint8>(22+i*2);
    SDL_SetRenderDrawColor(renderer_,12,shade,static_cast<Uint8>(shade+12),255);
    const SDL_FRect band{0.0F,h*0.45F+h*0.55F*static_cast<float>(i)/12.0F,w,h*0.55F/12.0F+1.0F};
    SDL_RenderFillRect(renderer_,&band);
  }

  const double half = static_cast<double>(track.half_width_mm())/1000.0;
  constexpr int spacing = 4000;
  const int first = std::max(0,(static_cast<int>(distance_mm)-12000)/spacing*spacing);
  const int last = std::min(track.length_mm(),(static_cast<int>(distance_mm)+420000)/spacing*spacing);
  const int count = (last-first+spacing-1)/spacing;
  for (int index=count-1;index>=0;--index) {
    const int start = first+index*spacing;
    const int end = std::min(start+spacing,last);
    const auto a = track.sample(static_cast<double>(start));
    const auto b = track.sample(static_cast<double>(end));
    strip(renderer_,camera,(start/spacing)%2==0 ? road_dark : road_light,a,b,-half,half);
    strip(renderer_,camera,side,a,b,-half-0.40,-half);
    strip(renderer_,camera,side,a,b,half,half+0.40);
    strip(renderer_,camera,cyan,a,b,-half,-half+0.12,0.055);
    strip(renderer_,camera,cyan,a,b,half-0.12,half,0.055);
    if ((start/spacing)%3==0) {
      strip(renderer_,camera,side,a,b,-half/3.0-0.035,-half/3.0+0.035,0.025);
      strip(renderer_,camera,side,a,b,half/3.0-0.035,half/3.0+0.035,0.025);
    }
    // Industrial portals at 48 m intervals, drawn from the same banked frame.
    if (start%48000==0) {
      for (const double x : {-half,half}) {
        polygon(renderer_,camera,side,{a.surface(x-0.28),a.surface(x+0.28),
                                       a.surface(x+0.28,6.0),a.surface(x-0.28,6.0)});
      }
      polygon(renderer_,camera,cyan,{a.surface(-half,5.7),a.surface(half,5.7),
                                     a.surface(half,6.0),a.surface(-half,6.0)});
    }
    for (const auto& item : track.features()) {
      if (item.distance_mm >= start && item.distance_mm < end) {
        feature(renderer_,camera,track,item);
      }
    }
    if (end==track.length_mm()) {
      strip(renderer_,camera,boost_color,track.sample(static_cast<double>(end-1000)),b,-half,half,0.03);
    }
  }

  // Original low-poly hovercraft, constructed in track-local coordinates.
  const auto hull = [&](double x,double y,double z) {
    return frame.surface(lateral+x,y)+frame.forward*z;
  };
  polygon(renderer_,camera,{0.05F,0.14F,0.22F,1.0F},
          {hull(0,0.68,2.1),hull(-1.3,0.48,-0.9),hull(0,0.45,-1.6),hull(1.3,0.48,-0.9)});
  polygon(renderer_,camera,{0.28F,0.56F,0.68F,1.0F},
          {hull(0,0.68,2.1),hull(-0.66,0.79,-0.9),hull(0,1.15,-0.65),hull(0.66,0.79,-0.9)});
  polygon(renderer_,camera,cyan,{hull(-1.3,0.48,-0.9),hull(-0.65,0.55,-0.9),
                                  hull(-0.65,0.55,-1.1),hull(-1.2,0.48,-1.1)});
  polygon(renderer_,camera,cyan,{hull(1.3,0.48,-0.9),hull(0.65,0.55,-0.9),
                                  hull(0.65,0.55,-1.1),hull(1.2,0.48,-1.1)});

  SDL_SetRenderDrawColor(renderer_,225,243,250,255);
  SDL_SetRenderScale(renderer_,2.0F,2.0F);
  SDL_RenderDebugText(renderer_,12.0F,12.0F,"VELOCITY NULL / GLASS RELAY");
  std::array<char,128> line{};
  const double kmh = static_cast<double>(state.speed_mm_per_tick)*0.432;
  std::snprintf(line.data(),line.size(),"%03.0f KM/H  |  %04d M / %d M",kmh,
                state.distance_mm/1000,track.length_mm()/1000);
  SDL_RenderDebugText(renderer_,12.0F,26.0F,line.data());
  std::snprintf(line.data(),line.size(),"BOOST %d  |  IMPACTS %d  |  %05.1f S",
                state.boosts,state.impacts,static_cast<double>(state.tick)/simulation::tick_rate);
  SDL_RenderDebugText(renderer_,12.0F,40.0F,line.data());
  if (state.boost_ticks>0) {
    SDL_SetRenderDrawColor(renderer_,80,255,160,255);
    SDL_RenderDebugText(renderer_,12.0F,54.0F,"BOOST ACTIVE");
  }
  if (state.phase==simulation::Phase::finished) {
    SDL_RenderDebugText(renderer_,12.0F,70.0F,"COURSE COMPLETE - R TO RESTART");
  }
  SDL_SetRenderDrawColor(renderer_,225,243,250,255);
  SDL_RenderDebugText(renderer_,12.0F,h*0.5F-16.0F,"A/D OR ARROWS STEER  |  SPACE BRAKE  |  R RESTART  |  ESC QUIT");
  SDL_SetRenderScale(renderer_,1.0F,1.0F);
  SDL_RenderPresent(renderer_);
}
}
