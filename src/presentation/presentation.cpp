#include "null_velocity/presentation.hpp"

#include <SDL3/SDL.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <initializer_list>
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
  } else if (item.kind==simulation::FeatureKind::target) {
    const double mid=(left+right)*0.5;
    const double radius=(right-left)*0.5;
    polygon(batch,camera,target_color,{frame.surface(mid,1.65),frame.surface(mid+radius,0.85),
      frame.surface(mid,0.15),frame.surface(mid-radius,0.85)});
    polygon(batch,camera,road_dark,{frame.surface(mid,1.35),frame.surface(mid+radius*0.60,0.85),
      frame.surface(mid,0.35),frame.surface(mid-radius*0.60,0.85)});
    polygon(batch,camera,{1.0F,0.85F,0.98F,1.0F},{frame.surface(mid,1.08),
      frame.surface(mid+radius*0.24,0.85),frame.surface(mid,0.62),
      frame.surface(mid-radius*0.24,0.85)});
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
std::string route_label(std::string_view name) {
  std::string label(name);
  for (auto& c:label) {
    if (c=='_') { c=' '; }
    else if (c>='a' && c<='z') { c=static_cast<char>(c-'a'+'A'); }
  }
  return label;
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
void fork_card(SDL_Renderer* renderer,const simulation::Route& route,float x,float y,
               float width,bool left_side,bool highlighted) {
  const Uint8 r=left_side ? 255 : 36;
  const Uint8 g=left_side ? 108 : 218;
  const Uint8 b=left_side ? 45 : 238;
  hud_rect(renderer,x,y,width,41.0F,14,23,38);
  hud_rect(renderer,x,y,width,highlighted ? 3.0F : 1.0F,r,g,b);
  centered_text(renderer,x,y+6.0F,width,
    (left_side ? "< " : "")+route_label(route.name)+(left_side ? "" : " >"),r,g,b);
  const auto boosts=std::count_if(route.track.features().begin(),route.track.features().end(),
    [](const simulation::Feature& item){return item.kind==simulation::FeatureKind::boost;});
  std::array<char,64> detail{};
  std::snprintf(detail.data(),detail.size(),"%d M / %d BOOSTS",route.track.length_mm()/1000,
                static_cast<int>(boosts));
  centered_text(renderer,x,y+18.0F,width,detail.data());
  if (highlighted) { centered_text(renderer,x,y+30.0F,width,"CURRENT LANE",r,g,b); }
}
void fork_hud(SDL_Renderer* renderer,const simulation::Course& course,const simulation::State& state,
              float screen_width) {
  constexpr int warning_mm=650000;
  const auto& route=course.route(state.route_id);
  const int remaining=route.track.length_mm()-state.distance_mm;
  const float width=std::min(530.0F,screen_width-24.0F);
  if (width<160.0F) { return; }
  const float x=(screen_width-width)*0.5F;
  constexpr float y=75.0F;
  if (route.fork() && remaining<=warning_mm) {
    const bool choose=remaining<=400000 && !route.track.enclosed(state.distance_mm);
    hud_rect(renderer,x,y,width,79.0F,7,12,22);
    std::array<char,80> title{};
    const double seconds=static_cast<double>(remaining)/
      static_cast<double>(std::max(1,state.speed_mm_per_tick)*simulation::tick_rate);
    std::snprintf(title.data(),title.size(),"FORK AHEAD: %d M / ~%.1f S",remaining/1000,seconds);
    centered_text(renderer,x,y+5.0F,width,title.data(),255,227,120);
    const float card_width=(width-12.0F)*0.5F;
    fork_card(renderer,course.route(route.left),x+4.0F,y+19.0F,card_width,true,
              choose && state.lateral_mm<0);
    fork_card(renderer,course.route(route.right),x+8.0F+card_width,y+19.0F,card_width,false,
              choose && state.lateral_mm>=0);
    centered_text(renderer,x,y+64.0F,width,"STEER INTO YOUR CHOSEN HALF BEFORE THE SPLIT");
    const float progress=1.0F-static_cast<float>(remaining)/static_cast<float>(warning_mm);
    hud_rect(renderer,x,y+77.0F,width*std::clamp(progress,0.0F,1.0F),2.0F,255,227,120);
  } else if (route.parent>=0 && state.distance_mm<100000) {
    hud_rect(renderer,x,y,width,18.0F,7,12,22);
    centered_text(renderer,x,y+5.0F,width,"ROUTE LOCKED: "+route_label(route.name),120,245,180);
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

void Display::draw(const simulation::Course& course,const simulation::State& state,
                   simulation::RenderPosition position) {
  const auto& active=course.route(position.route_id);
  const auto& track=active.track;
  const double distance_mm=position.distance_mm;
  const double lateral_mm=position.lateral_mm;
  int width{}, height{};
  if (!SDL_GetRenderOutputSize(renderer_,&width,&height) || width <= 0 || height <= 0) { return; }
  const auto frame = track.sample(distance_mm);
  const double lateral = lateral_mm/1000.0;
  const double closure = std::clamp(frame.sweep_radians/3.141592653589793,0.0,1.0);
  const double camera_lateral = lateral;
  const double camera_height = std::lerp(4.1,std::min(1.7,frame.width_m/10.0),closure);
  const double camera_back = std::lerp(9.0,5.5,closure);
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
    const double half=static_cast<double>(road.half_width_mm())/1000.0;
    const auto a=road.sample(static_cast<double>(start));
    const auto b=road.sample(static_cast<double>(end));
    const Color edge_color=patch.route->offset_mm<0 ? orange : cyan;
    strip(batch,camera,(start/spacing)%2==0 ? road_dark : road_light,a,b,-half,half);
    if (a.sweep_radians<3.0 && b.sweep_radians<3.0 &&
        (patch.route->parent<0 || start>=12000)) {
      strip(batch,camera,side,a,b,-half-0.40,-half);
      strip(batch,camera,side,a,b,half,half+0.40);
    }
    strip(batch,camera,edge_color,a,b,-half,-half+0.12,0.055);
    strip(batch,camera,edge_color,a,b,half-0.12,half,0.055);
    if ((start/spacing)%3==0) {
      strip(batch,camera,side,a,b,-half/3.0-0.035,-half/3.0+0.035,0.025);
      strip(batch,camera,side,a,b,half/3.0-0.035,half/3.0+0.035,0.025);
    }
    if (a.sweep_radians>=0.6 && start%24000==0) {
      const auto rib = road.sample(static_cast<double>(std::min(start+350,end)));
      strip(batch,camera,side,a,rib,-half,half,0.05);
    }
    // Industrial portals at 48 m intervals, drawn from the same banked frame.
    if (start%48000==0 && a.sweep_radians<0.6 && (patch.route->parent<0 || start>0)) {
      for (const double x : {-half,half}) {
        polygon(batch,camera,side,{a.surface(x-0.28),a.surface(x+0.28),
                                       a.surface(x+0.28,6.0),a.surface(x-0.28,6.0)});
      }
      polygon(batch,camera,edge_color,{a.surface(-half,5.7),a.surface(half,5.7),
                                     a.surface(half,6.0),a.surface(-half,6.0)});
    }
    int feature_index=0;
    for (const auto& item : road.features()) {
      const int id=patch.route->feature_offset+feature_index++;
      if (!state.feature_destroyed(id) && item.distance_mm >= start && item.distance_mm < end) {
        feature(batch,camera,road,item);
      }
    }
    if (patch.route->fork() && road.length_mm()-start<=350000) {
      // Color-coded route guidance, with both lanes meeting their branch surface exactly.
      strip(batch,camera,orange,a,b,-half+0.5,-half+0.72,0.075);
      strip(batch,camera,cyan,a,b,half-0.72,half-0.5,0.075);
      if ((start/spacing)%2==0) {
        strip(batch,camera,side,a,b,-0.09,0.09,0.04);
      }
    }
    if (end==road.length_mm()) {
      const auto marker=road.sample(static_cast<double>(end-1000));
      if (patch.route->fork()) {
        strip(batch,camera,orange,marker,b,-half,0.0,0.06);
        strip(batch,camera,cyan,marker,b,0.0,half,0.06);
      } else {
        strip(batch,camera,boost_color,marker,b,-half,half,0.03);
      }
    }
  }

  if (state.beam_ticks>0 && state.route_id==position.route_id &&
      static_cast<double>(state.beam_end_mm)>distance_mm+1800.0) {
    const double beam_x=static_cast<double>(state.beam_lateral_mm)/1000.0;
    const Color beam_color=state.beam_hit ? Color{1.0F,0.76F,0.25F,1.0F} :
                                          Color{0.43F,0.95F,1.0F,1.0F};
    const int beam_start=static_cast<int>(distance_mm)+1800;
    for (int start=beam_start;start<state.beam_end_mm;start+=4000) {
      const auto a=track.sample(static_cast<double>(start));
      const auto b=track.sample(static_cast<double>(std::min(start+4000,state.beam_end_mm)));
      strip(batch,camera,beam_color,a,b,beam_x-0.075,beam_x+0.075,0.75);
    }
    if (state.beam_hit) {
      const auto impact=track.sample(static_cast<double>(state.beam_end_mm));
      polygon(batch,camera,beam_color,{impact.surface(beam_x,1.55),
        impact.surface(beam_x+0.55,0.75),impact.surface(beam_x,0.05),
        impact.surface(beam_x-0.55,0.75)});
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
                state.boosts,state.impacts,static_cast<double>(state.tick)/simulation::tick_rate);
  SDL_RenderDebugText(renderer_,12.0F,40.0F,line.data());
  std::snprintf(line.data(),line.size(),"SCORE %06d  |  COMBO X%d  |  HITS %d",
                state.score,std::max(1,state.combo),state.hits);
  hud_text(renderer_,12.0F,54.0F,line.data(),255,225,135);
  if (state.phase==simulation::Phase::racing) {
    const int lock=simulation::pulse_target(current_route.track,state,current_route.feature_offset);
    const std::string status=state.fire_cooldown>0 ? (lock>=0 ? "TARGET IN RANGE / RECHARGING" : "PULSE RECHARGING") :
      (lock>=0 ? "TARGET IN RANGE / FIRE" : "PULSE READY / 80 M RANGE");
    centered_text(renderer_,0.0F,h*0.5F-32.0F,w*0.5F,status,
                  lock>=0 ? 255 : 115,lock>=0 ? 162 : 225,lock>=0 ? 64 : 245);
  }
  fork_hud(renderer_,course,state,w*0.5F);
  if (state.boost_ticks>0) {
    SDL_SetRenderDrawColor(renderer_,80,255,160,255);
    SDL_RenderDebugText(renderer_,12.0F,66.0F,"BOOST ACTIVE");
  }
  if (state.phase==simulation::Phase::finished) {
    std::snprintf(line.data(),line.size(),"COURSE COMPLETE  |  SCORE %d  |  %d/%d HITS",
                  state.score,state.hits,state.shots);
    centered_text(renderer_,0.0F,100.0F,w*0.5F,line.data(),120,245,180);
    centered_text(renderer_,0.0F,114.0F,w*0.5F,"R / START TO RESTART");
  }
  SDL_SetRenderDrawColor(renderer_,225,243,250,255);
  SDL_RenderDebugText(renderer_,12.0F,h*0.5F-16.0F,gamepad_
    ? "STICK STEER | RT / SOUTH FIRE | LT BRAKE | START RESTART"
    : "A/D STEER | J / CTRL FIRE | SPACE BRAKE | R RESTART | ESC QUIT");
  SDL_SetRenderScale(renderer_,1.0F,1.0F);
  SDL_RenderPresent(renderer_);
}
}
