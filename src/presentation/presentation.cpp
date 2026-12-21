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

void strip(MeshBatch& batch, const Camera& camera, Color color,
           const simulation::Frame& a, const simulation::Frame& b,
           double left, double right, double height = 0.0) {
  const double span = std::max(a.sweep_radians,b.sweep_radians)*(right-left)/a.width_m;
  const int count = std::max(1,static_cast<int>(std::ceil(span/0.25)));
  for (int i=0;i<count;++i) {
    const double lo = std::lerp(left,right,static_cast<double>(i)/count);
    const double hi = std::lerp(left,right,static_cast<double>(i+1)/count);
    polygon(batch,camera,color,{a.surface(lo,height),a.surface(hi,height),
                                    b.surface(hi,height),b.surface(lo,height)});
  }
}
void feature(MeshBatch& batch, const Camera& camera,
             const simulation::Track& track, const simulation::Feature& item) {
  const double at = static_cast<double>(item.distance_mm);
  const double left = static_cast<double>(item.lateral_mm-item.half_width_mm)/1000.0;
  const double right = static_cast<double>(item.lateral_mm+item.half_width_mm)/1000.0;
  const auto frame = track.sample(at);
  if (item.kind == simulation::FeatureKind::boost) {
    const auto back = track.sample(at-1800.0);
    strip(batch,camera,boost_color,back,frame,left,right,0.045);
    const double mid = (left+right)*0.5;
    strip(batch,camera,road_dark,back,frame,mid-0.12,mid+0.12,0.06);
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
  SDL_SetRenderVSync(renderer_,1);
  connect_gamepad();
}
Display::~Display() {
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
    if (event.type == SDL_EVENT_KEY_DOWN && !event.key.repeat &&
        event.key.scancode == SDL_SCANCODE_R) { controls.restart = true; }
  }
  const bool* keys = SDL_GetKeyboardState(nullptr);
  const bool left = keys[SDL_SCANCODE_LEFT] || keys[SDL_SCANCODE_A];
  const bool right = keys[SDL_SCANCODE_RIGHT] || keys[SDL_SCANCODE_D];
  controls.race = {(static_cast<int>(right)-static_cast<int>(left))*simulation::steering_max,
                   keys[SDL_SCANCODE_DOWN] || keys[SDL_SCANCODE_S] || keys[SDL_SCANCODE_SPACE]};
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
    const bool start = SDL_GetGamepadButton(gamepad_,SDL_GAMEPAD_BUTTON_START);
    controls.restart = controls.restart || (start && !restart_held_);
    controls.quit = controls.quit || SDL_GetGamepadButton(gamepad_,SDL_GAMEPAD_BUTTON_BACK);
    restart_held_ = start;
  }
  controls.quit = controls.quit || keys[SDL_SCANCODE_ESCAPE];
  return controls;
}

void Display::draw(const simulation::Track& track, const simulation::State& state,
                   double distance_mm, double lateral_mm) {
  int width{}, height{};
  if (!SDL_GetRenderOutputSize(renderer_,&width,&height) || width <= 0 || height <= 0) { return; }
  const auto frame = track.sample(distance_mm);
  const double lateral = lateral_mm/1000.0;
  const double closure = std::clamp(frame.sweep_radians/3.141592653589793,0.0,1.0);
  const double camera_lateral = lateral*std::lerp(0.60,1.0,closure);
  const double camera_height = std::lerp(4.1,std::min(1.7,frame.width_m/10.0),closure);
  const double camera_back = std::lerp(9.0,5.5,closure);
  const Vec3 eye = frame.surface(camera_lateral,camera_height)-frame.forward*camera_back;
  const auto ahead = track.sample(distance_mm+std::lerp(18000.0,10000.0,closure));
  const Vec3 lookahead = ahead.surface(lateral*std::lerp(0.35,1.0,closure),0.5);
  const Vec3 local_aim = frame.surface(lateral,0.5)+frame.forward*10.0;
  const Vec3 aim = lookahead*(1.0-closure)+local_aim*closure;
  const Vec3 forward = normal(aim-eye);
  const Vec3 right = normal(cross(frame.surface_up(camera_lateral),forward));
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

  MeshBatch batch;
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
    strip(batch,camera,(start/spacing)%2==0 ? road_dark : road_light,a,b,-half,half);
    if (a.sweep_radians<3.0 && b.sweep_radians<3.0) {
      strip(batch,camera,side,a,b,-half-0.40,-half);
      strip(batch,camera,side,a,b,half,half+0.40);
    }
    strip(batch,camera,cyan,a,b,-half,-half+0.12,0.055);
    strip(batch,camera,cyan,a,b,half-0.12,half,0.055);
    if ((start/spacing)%3==0) {
      strip(batch,camera,side,a,b,-half/3.0-0.035,-half/3.0+0.035,0.025);
      strip(batch,camera,side,a,b,half/3.0-0.035,half/3.0+0.035,0.025);
    }
    if (a.sweep_radians>=0.6 && start%24000==0) {
      const auto rib = track.sample(static_cast<double>(std::min(start+350,end)));
      strip(batch,camera,side,a,rib,-half,half,0.05);
    }
    // Industrial portals at 48 m intervals, drawn from the same banked frame.
    if (start%48000==0 && a.sweep_radians<0.6) {
      for (const double x : {-half,half}) {
        polygon(batch,camera,side,{a.surface(x-0.28),a.surface(x+0.28),
                                       a.surface(x+0.28,6.0),a.surface(x-0.28,6.0)});
      }
      polygon(batch,camera,cyan,{a.surface(-half,5.7),a.surface(half,5.7),
                                     a.surface(half,6.0),a.surface(-half,6.0)});
    }
    for (const auto& item : track.features()) {
      if (item.distance_mm >= start && item.distance_mm < end) {
        feature(batch,camera,track,item);
      }
    }
    if (end==track.length_mm()) {
      strip(batch,camera,boost_color,track.sample(static_cast<double>(end-1000)),b,-half,half,0.03);
    }
  }

  // Original low-poly hovercraft, constructed in track-local coordinates.
  const auto hull = [&](double x,double y,double z) {
    return frame.surface(lateral,y)+frame.surface_right(lateral)*x+frame.forward*z;
  };
  polygon(batch,camera,{0.05F,0.14F,0.22F,1.0F},
          {hull(0,0.68,2.1),hull(-1.3,0.48,-0.9),hull(0,0.45,-1.6),hull(1.3,0.48,-0.9)});
  polygon(batch,camera,{0.28F,0.56F,0.68F,1.0F},
          {hull(0,0.68,2.1),hull(-0.66,0.79,-0.9),hull(0,1.15,-0.65),hull(0.66,0.79,-0.9)});
  polygon(batch,camera,cyan,{hull(-1.3,0.48,-0.9),hull(-0.65,0.55,-0.9),
                                  hull(-0.65,0.55,-1.1),hull(-1.2,0.48,-1.1)});
  polygon(batch,camera,cyan,{hull(1.3,0.48,-0.9),hull(0.65,0.55,-0.9),
                                  hull(0.65,0.55,-1.1),hull(1.2,0.48,-1.1)});

  batch.draw(renderer_);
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
  if (track.enclosed(state.distance_mm)) {
    SDL_RenderDebugText(renderer_,12.0F,54.0F,"ENCLOSED / FULL SURFACE TRAVERSAL");
  }
  if (state.boost_ticks>0) {
    SDL_SetRenderDrawColor(renderer_,80,255,160,255);
    SDL_RenderDebugText(renderer_,12.0F,66.0F,"BOOST ACTIVE");
  }
  if (state.phase==simulation::Phase::finished) {
    SDL_RenderDebugText(renderer_,12.0F,80.0F,"COURSE COMPLETE - R / START TO RESTART");
  }
  SDL_SetRenderDrawColor(renderer_,225,243,250,255);
  SDL_RenderDebugText(renderer_,12.0F,h*0.5F-16.0F,gamepad_
    ? "STICK / D-PAD STEER  |  LT / EAST BRAKE  |  START RESTART  |  BACK QUIT"
    : "A/D OR ARROWS STEER  |  SPACE BRAKE  |  R RESTART  |  ESC QUIT");
  SDL_SetRenderScale(renderer_,1.0F,1.0F);
  SDL_RenderPresent(renderer_);
}
}
