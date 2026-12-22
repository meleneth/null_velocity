#include "null_velocity/simulation.hpp"
#include "tracks.hpp"
#include "handling.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace simulation {
namespace {
constexpr double radians = std::numbers::pi / 180.0;
constexpr int normal_limit = 1050;
constexpr int boosted_limit = 1500;
constexpr int vehicle_half_width = 450;
constexpr int drift_response_ticks = 28;
constexpr int gravity_slip = 20;

// Integer sine (Bhaskara approximation), scaled by 1000. Keep the
// authoritative handling path independent of platform floating-point math.
int sine_milli(int degrees) {
  int angle=degrees%360;
  if(angle<0) { angle+=360; }
  const int sign=angle>180 ? -1 : 1;
  if(angle>180) { angle-=180; }
  const int product=angle*(180-angle);
  return sign*4000*product/(40500-product);
}
int steering_authority(int speed) {
  return std::clamp(230-speed/14,120,210);
}


// Integrals of unit-speed yaw/pitch interpolation. The sinc form stays stable
// when either angular velocity, or their sum/difference, approaches zero.
double sinc(double x) {
  return std::abs(x) < 1e-8 ? 1.0 - x*x/6.0 : std::sin(x)/x;
}
double integral_sin(double phase, double rate, double t) {
  const double half = rate*t*0.5;
  return t*sinc(half)*std::sin(phase+half);
}
double integral_cos(double phase, double rate, double t) {
  const double half = rate*t*0.5;
  return t*sinc(half)*std::cos(phase+half);
}
Vec3 advance(Vec3 origin, double yaw, double turn, double pitch,
             double climb, double length, double t) {
  const double x = 0.5*(integral_sin(yaw+pitch,turn+climb,t) +
                        integral_sin(yaw-pitch,turn-climb,t));
  const double y = integral_sin(pitch,climb,t);
  const double z = 0.5*(integral_cos(yaw+pitch,turn+climb,t) +
                        integral_cos(yaw-pitch,turn-climb,t));
  return origin + Vec3{x,y,z}*length;
}
}

Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec3 operator*(Vec3 a, double scale) { return {a.x * scale, a.y * scale, a.z * scale}; }
double dot(Vec3 a, Vec3 b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
Vec3 Frame::surface(double lateral, double height) const {
  if (sweep_radians == 0.0) { return center + right*lateral + up*height; }
  const double theta = lateral*sweep_radians/width_m;
  const double half = theta*0.5;
  // Stable form of R*sin(theta), R*(1-cos(theta)) near a flat section.
  const double x = lateral*sinc(theta);
  const double y = lateral*std::sin(half)*sinc(half);
  return center + right*x + up*y + surface_up(lateral)*height;
}
Vec3 Frame::surface_right(double lateral) const {
  const double theta = sweep_radians == 0.0 ? 0.0 : lateral*sweep_radians/width_m;
  return right*std::cos(theta) + up*std::sin(theta);
}
Vec3 Frame::surface_up(double lateral) const {
  const double theta = sweep_radians == 0.0 ? 0.0 : lateral*sweep_radians/width_m;
  return up*std::cos(theta) - right*std::sin(theta);
}

Track::Track(int width_mm, std::span<const SegmentSpec> segments,
             std::span<const Feature> features, TrackOrigin anchor)
    : width_mm_(width_mm), features_(features.begin(), features.end()) {
  if (width_mm < 4000 || width_mm > 64000 || width_mm%2 != 0 || segments.empty()) {
    throw std::invalid_argument("invalid track width or empty track");
  }
  Vec3 origin = anchor.center;
  double heading = anchor.heading;
  int bank=0, pitch_degrees=0;
  int sweep = 0, current_width=width_mm;
  for (const auto& spec : segments) {
    const double turn = static_cast<double>(spec.turn_degrees) * radians;
    const int next_width=spec.width_mm==0 ? current_width : spec.width_mm;
    const double next_pitch = static_cast<double>(spec.pitch_degrees)*radians;
    const double pitch=static_cast<double>(pitch_degrees)*radians;
    const double climb = next_pitch-pitch;
    if (spec.length_mm < 10000 || spec.length_mm > 500000 ||
        spec.turn_degrees < -120 || spec.turn_degrees > 120 ||
        spec.bank_degrees < -65 || spec.bank_degrees > 65 ||
        spec.pitch_degrees < -45 || spec.pitch_degrees > 45 ||
        spec.sweep_degrees < 0 || spec.sweep_degrees > 360 ||
        next_width<4000 || next_width>64000 || next_width%2!=0 ||
        std::hypot(turn,climb) * static_cast<double>(std::max(current_width,next_width)) >=
            2.0 * static_cast<double>(spec.length_mm) ||
        length_mm_ > 100000000 - spec.length_mm) {
      throw std::invalid_argument("invalid track segment");
    }
    segments_.push_back({spec, length_mm_, origin, heading, bank, pitch_degrees, sweep,current_width});
    current_width=next_width;
    origin = advance(origin, heading, turn, pitch, climb,
                     static_cast<double>(spec.length_mm)/1000.0, 1.0);
    pitch_degrees = spec.pitch_degrees;
    sweep = spec.sweep_degrees;
    heading += turn;
    bank = spec.bank_degrees;
    length_mm_ += spec.length_mm;
  }
  if (features_.size()>static_cast<std::size_t>(max_features)) { throw std::invalid_argument("too many features"); }
  int previous = 0;
  for (const auto& feature : features_) {
    const int half=half_width_mm(feature.distance_mm);
    if (feature.distance_mm <= previous || feature.distance_mm >= length_mm_ || feature.points<0 || feature.points>10000 ||
        feature.half_width_mm <= 0 || feature.half_width_mm > half ||
        feature.lateral_mm < -half + feature.half_width_mm ||
        feature.lateral_mm > half - feature.half_width_mm) {
      throw std::invalid_argument("invalid or unordered track feature");
    }
    previous = feature.distance_mm;
  }
}

const Track::Segment& Track::locate(double distance) const {
  const auto found = std::upper_bound(segments_.begin(), segments_.end(), distance,
    [](double value, const Segment& segment) { return value < static_cast<double>(segment.start_mm); });
  return *(found - 1);
}

bool Track::enclosed(int distance_mm) const {
  const int distance = std::clamp(distance_mm,0,length_mm_);
  const auto& segment = locate(static_cast<double>(distance));
  if (distance == segment.start_mm) { return segment.initial_sweep == 360; }
  if (distance == segment.start_mm + segment.spec.length_mm) {
    return segment.spec.sweep_degrees == 360;
  }
  return segment.initial_sweep == 360 && segment.spec.sweep_degrees == 360;
}

int Track::half_width_mm(int distance_mm) const {
  const int distance=std::clamp(distance_mm,0,length_mm_);
  const auto& segment=locate(static_cast<double>(distance));
  const int target=segment.spec.width_mm==0 ? segment.initial_width : segment.spec.width_mm;
  const auto change=static_cast<std::int64_t>(target-segment.initial_width)*
                    (distance-segment.start_mm)/segment.spec.length_mm;
  return (segment.initial_width+static_cast<int>(change))/2;
}
int Track::wrap_lateral(int lateral_mm,int distance_mm) const {
  const int half=half_width_mm(distance_mm);
  const int width=2*half;
  int result=lateral_mm%width;
  if (result>=half) { result-=width; }
  if (result<-half) { result+=width; }
  return result;
}

int Track::lateral_delta(int from_mm, int to_mm, int distance_mm) const {
  const int delta = to_mm - from_mm;
  return enclosed(distance_mm) ? wrap_lateral(delta,distance_mm) : delta;
}

int Track::lateral_drift(int distance_mm,int lateral_mm,int speed_mm_per_tick) const {
  const int distance=std::clamp(distance_mm,0,length_mm_);
  const auto& segment=locate(static_cast<double>(distance));
  const auto& spec=segment.spec;
  const int offset=distance-segment.start_mm;
  const auto interpolate=[&](int from,int to) {
    return from+static_cast<int>(static_cast<std::int64_t>(to-from)*offset/spec.length_mm);
  };
  const int bank=interpolate(segment.initial_bank,spec.bank_degrees);
  const int sweep=interpolate(segment.initial_sweep,spec.sweep_degrees);
  const int half=half_width_mm(distance);
  // Local tangent rotates around the cross-section: the same turn pushes
  // differently on the floor, walls or roof of a closed conduit.
  const int angle=bank+std::clamp(lateral_mm,-half,half)*sweep/(2*half);
  const int tangent_horizontal=sine_milli(angle+90);
  const int tangent_vertical=sine_milli(angle);
  const int pitch_change=spec.pitch_degrees-segment.initial_pitch;
  const int curvature=spec.turn_degrees*tangent_horizontal+pitch_change*tangent_vertical;
  const int speed=std::clamp(speed_mm_per_tick,0,boosted_limit);
  // Approximate centrifugal acceleration (v^2 * radians per mm), then turn
  // it into a bounded equilibrium slip velocity. Gravity also acts downhill.
  // 31416 / 1800000 approximates radians per degree, tangent is scaled by 1000.
  const auto numerator=static_cast<std::int64_t>(curvature)*speed*speed*31416*drift_response_ticks;
  const auto denominator=static_cast<std::int64_t>(spec.length_mm)*1800000*1000;
  const int slip=static_cast<int>(-numerator/denominator)-gravity_slip*tangent_vertical/1000;
  // Extreme boosted bends still leave enough steering authority to escape
  // the wall. The pilot must countersteer rather than fight an unwinnable rail.
  const int max_slip=steering_authority(boosted_limit)*4/5;
  return std::clamp(slip,-max_slip,max_slip);
}

int Track::tube_grip_speed(int distance_mm,int lateral_mm,TubeGripTuning tuning) const {
  const int distance=std::clamp(distance_mm,0,length_mm_);
  const auto& segment=locate(static_cast<double>(distance));
  const int half=half_width_mm(distance);
  // A right turn unloads the right/inner wall and loads the left/outer wall.
  // A 45-degree bend over 200 m sets the reference strength.
  const int angle=std::clamp(lateral_mm,-half,half)*180/half;
  const auto numerator=static_cast<std::int64_t>(segment.spec.turn_degrees)*
    sine_milli(angle)*200000*std::clamp(tuning.corner_bias,0,1000);
  const auto denominator=static_cast<std::int64_t>(segment.spec.length_mm)*45*1000;
  const int corner_bias=std::clamp(tuning.corner_bias,0,1000);
  const int bias=std::clamp(static_cast<int>(numerator/denominator),-corner_bias/2,corner_bias);
  return std::max(100,std::clamp(tuning.engage_speed,100,2000)+bias);
}

Frame Track::sample(double distance_mm) const {
  const double distance = std::clamp(distance_mm, 0.0, static_cast<double>(length_mm_));
  const auto& segment = locate(distance);
  const double t = (distance - static_cast<double>(segment.start_mm)) /
                   static_cast<double>(segment.spec.length_mm);
  const double turn = static_cast<double>(segment.spec.turn_degrees) * radians;
  const double heading = segment.heading + turn * t;
  const double bank = std::lerp(static_cast<double>(segment.initial_bank)*radians,
      static_cast<double>(segment.spec.bank_degrees) * radians, t);
  const double initial_pitch=static_cast<double>(segment.initial_pitch)*radians;
  const double climb = static_cast<double>(segment.spec.pitch_degrees)*radians-initial_pitch;
  const double pitch = initial_pitch+climb*t;
  const double sweep = std::lerp(static_cast<double>(segment.initial_sweep),
                                 static_cast<double>(segment.spec.sweep_degrees), t)*radians;
  const Vec3 forward{std::sin(heading)*std::cos(pitch), std::sin(pitch),
                     std::cos(heading)*std::cos(pitch)};
  const Vec3 flat_right{std::cos(heading), 0.0, -std::sin(heading)};
  const Vec3 vertical{-std::sin(heading)*std::sin(pitch),std::cos(pitch),
                      -std::cos(heading)*std::sin(pitch)};
  return {advance(segment.origin, segment.heading, turn, initial_pitch, climb,
                  static_cast<double>(segment.spec.length_mm)/1000.0, t),
          forward, flat_right * std::cos(bank) + vertical * std::sin(bank),
          vertical * std::cos(bank) - flat_right * std::sin(bank),
          sweep, std::lerp(static_cast<double>(segment.initial_width),
            static_cast<double>(segment.spec.width_mm==0 ? segment.initial_width : segment.spec.width_mm),t)/1000.0};
}

Course::Course(std::span<const RouteSpec> specs) {
  if (specs.empty() || specs.size()>256) { throw std::invalid_argument("invalid course route count"); }
  const int count = static_cast<int>(specs.size());
  std::vector<int> parents(specs.size(),-1);
  std::vector<int> offsets(specs.size(),0);
  for (int i=0;i<count;++i) {
    const auto& spec = specs[static_cast<std::size_t>(i)];
    if (spec.name.empty()) { throw std::invalid_argument("empty route name"); }
    for (int j=0;j<i;++j) {
      if (specs[static_cast<std::size_t>(j)].name==spec.name) {
        throw std::invalid_argument("duplicate route name");
      }
    }
    if (spec.left==-1 && spec.right==-1) { continue; }
    if (spec.left<=i || spec.right<=i || spec.left>=count || spec.right>=count ||
        spec.left==spec.right || spec.segments.empty()) {
      throw std::invalid_argument("invalid fork references: routes must be parent-before-child");
    }
    const auto& exit = spec.segments.back();
    int exit_width=spec.width_mm;
    for (const auto& segment:spec.segments) { if (segment.width_mm!=0) { exit_width=segment.width_mm; } }
    if (exit.bank_degrees!=0 || exit.pitch_degrees!=0 || exit.sweep_degrees!=0 ||
        exit_width<8000 || exit_width%4!=0) {
      throw std::invalid_argument("fork requires flat open exit and two equal-width children");
    }
    for (const int child : {spec.left,spec.right}) {
      const auto index = static_cast<std::size_t>(child);
      if (parents[index]!=-1 || specs[index].width_mm!=exit_width/2) {
        throw std::invalid_argument("route has multiple parents or incorrect fork width");
      }
      parents[index]=i;
      offsets[index]=child==spec.left ? -exit_width/4 : exit_width/4;
      const auto& child_segments=specs[index].segments;
      if (child_segments.empty() ||
          (child==spec.left ? child_segments.front().turn_degrees>=0 :
                              child_segments.front().turn_degrees<=0)) {
        throw std::invalid_argument("fork children must first turn away from the center seam");
      }
    }
  }
  routes_.reserve(specs.size());
  int feature_offset=0,vehicle_offset=0;
  for (int i=0;i<count;++i) {
    const auto index=static_cast<std::size_t>(i);
    const auto& spec=specs[index];
    const int parent=parents[index];
    TrackOrigin anchor{};
    int start=0;
    if (i!=0) {
      if (parent<0) { throw std::invalid_argument("unreachable route"); }
      const auto& previous=route(parent);
      const auto exit=previous.track.sample(static_cast<double>(previous.track.length_mm()));
      anchor={exit.surface(static_cast<double>(offsets[index])/1000.0),
              std::atan2(exit.forward.x,exit.forward.z)};
      start=previous.start_mm+previous.track.length_mm();
    }
    if (start>100000000) { throw std::invalid_argument("course path too long"); }
    if (spec.features.size()>static_cast<std::size_t>(max_features-feature_offset)) {
      throw std::invalid_argument("too many course features");
    }
    if (spec.vehicles.size()>static_cast<std::size_t>(max_vehicles-vehicle_offset)) {
      throw std::invalid_argument("too many course vehicles");
    }
    routes_.push_back({spec.name,Track(spec.width_mm,spec.segments,spec.features,anchor),
                       parent,spec.left,spec.right,start,offsets[index],feature_offset,vehicle_offset,
                       std::vector<VehicleSpec>(spec.vehicles.begin(),spec.vehicles.end()),spec.theme,
                       std::vector<Checkpoint>(spec.checkpoints.begin(),spec.checkpoints.end())});
    const auto& built=routes_.back();
    int previous_checkpoint=0;
    for (const auto& checkpoint:built.checkpoints) {
      if (checkpoint.distance_mm<=previous_checkpoint ||
          checkpoint.distance_mm>=built.track.length_mm() ||
          checkpoint.seconds<1 || checkpoint.seconds>30) {
        throw std::invalid_argument("invalid or unordered checkpoint");
      }
      previous_checkpoint=checkpoint.distance_mm;
    }
    for (const auto& vehicle:built.vehicles) {
      if (vehicle.distance_mm<=0 || vehicle.distance_mm>=built.track.length_mm() ||
          vehicle.speed_mm_per_tick<100 || vehicle.speed_mm_per_tick>700 ||
          vehicle.half_width_mm<300 || vehicle.half_width_mm>2500 ||
          vehicle.weave_mm<0 || vehicle.weave_mm>8000 ||
          vehicle.points<0 || vehicle.points>10000 ||
          std::abs(static_cast<std::int64_t>(vehicle.lateral_mm))+vehicle.half_width_mm+
          vehicle.weave_mm>built.track.half_width_mm(vehicle.distance_mm)) {
        throw std::invalid_argument("invalid vehicle encounter");
      }
    }
    vehicle_offset+=static_cast<int>(spec.vehicles.size());
    feature_offset+=static_cast<int>(spec.features.size());
    if (routes_.back().track.length_mm()>100000000-start) {
      throw std::invalid_argument("course path too long");
    }
  }
}
const Route& Course::route(int id) const {
  return routes_.at(static_cast<std::size_t>(id));
}
Course make_course() {
  static_assert(generated::tracks::schema_version == 7);
  return Course(generated::tracks::routes);
}
Course make_handling_course() {
  static_assert(generated::handling::schema_version==7);
  return Course(generated::handling::routes);
}
namespace {
void validate_rules(RunRules rules,TubeGripTuning tube) {
  if (rules.countdown_ticks<0 || rules.countdown_ticks>10*tick_rate ||
      rules.initial_ticks<0 || rules.max_ticks<rules.initial_ticks ||
      rules.max_ticks>120*tick_rate ||
      (rules.initial_ticks==0 && rules.max_ticks!=0)) {
    throw std::invalid_argument("invalid run rules");
  }
  if(tube.engage_speed<100 || tube.engage_speed>2000 || tube.corner_bias<0 || tube.corner_bias>1000 ||
     tube.hysteresis<0 || tube.hysteresis>100 || tube.recovery_velocity<40 || tube.recovery_velocity>230) {
    throw std::invalid_argument("invalid tube handling tuning");
  }
}
}
Race::Race(const Track& track, RunRules rules,TubeGripTuning tube) : track_(&track), rules_(rules), tube_(tube) {
  validate_rules(rules_,tube_);
  reset();
}
Race::Race(const Course& course, RunRules rules,TubeGripTuning tube) : course_(&course), rules_(rules), tube_(tube) {
  validate_rules(rules_,tube_);
  reset();
}
void Race::reset() {
  state_={};
  state_.timed=rules_.initial_ticks>0;
  state_.remaining_ticks=rules_.initial_ticks;
  state_.countdown_ticks=rules_.countdown_ticks;
  if (state_.countdown_ticks>0) {
    state_.phase=Phase::countdown;
    state_.speed_mm_per_tick=0;
  }
}
Grade finish_grade(const State& state) {
  if (state.phase!=Phase::finished || !state.timed) { return Grade::none; }
  const int distance=std::max(1,state.total_distance_mm/1000);
  // Score density normalizes different route lengths; damage is cumulative,
  // so repairing at the finish cannot erase mistakes.
  const auto density=static_cast<std::int64_t>(state.score)*1000/distance;
  if (state.remaining_ticks>=8*tick_rate && density>=800 && state.damage_taken<=20) { return Grade::s; }
  if (state.remaining_ticks>=4*tick_rate && density>=500 && state.damage_taken<=60) { return Grade::a; }
  if (state.remaining_ticks>=tick_rate && density>=250 && state.damage_taken<=160) { return Grade::b; }
  return Grade::c;
}
const Track& Race::active_track() const {
  return course_ ? course_->route(state_.route_id).track : *track_;
}

bool State::feature_destroyed(int feature_id) const {
  if (feature_id<0 || feature_id>=max_features) { return false; }
  const auto word=static_cast<std::size_t>(feature_id/64);
  const auto bit=static_cast<unsigned>(feature_id%64);
  return (destroyed_features[word] & (std::uint64_t{1}<<bit))!=0;
}

int aim_target(const Track& track,const State& state,int offset) {
  int index=0;
  for (const auto& item:track.features()) {
    const int id=offset+index++;
    if (item.distance_mm<=state.distance_mm || (item.kind==FeatureKind::boost || item.kind==FeatureKind::repair) ||
        state.feature_destroyed(id)) { continue; }
    if (item.distance_mm-state.distance_mm>plasma_range_mm) { break; }
    const int delta=track.lateral_delta(state.lateral_mm,item.lateral_mm,item.distance_mm);
    if (std::abs(delta)<=item.half_width_mm+plasma_radius_mm) { return index-1; }
  }
  return -1;
}

AimContact aim_contact(const Route& route,const State& state) {
  AimContact result{};
  result.distance_mm=std::min(route.track.length_mm(),state.distance_mm+plasma_range_mm);
  const int fixed_hit=aim_target(route.track,state,route.feature_offset);
  if (fixed_hit>=0) {
    result={ContactKind::feature,fixed_hit,route.track.features()[static_cast<std::size_t>(fixed_hit)].distance_mm};
  }
  for (std::size_t i=0;i<route.vehicles.size();++i) {
    const auto& spec=route.vehicles[i];
    const auto& actor=state.vehicles[static_cast<std::size_t>(route.vehicle_offset)+i];
    if (actor.phase!=VehiclePhase::active || actor.distance_mm<=state.distance_mm ||
        actor.distance_mm>result.distance_mm) { continue; }
    if (std::abs(route.track.lateral_delta(state.lateral_mm,actor.lateral_mm,actor.distance_mm))>
        spec.half_width_mm+plasma_radius_mm) { continue; }
    result={spec.kind==VehicleKind::traffic ? ContactKind::traffic : ContactKind::hostile,
            static_cast<int>(i),actor.distance_mm};
  }
  return result;
}

void Race::emit(EffectKind kind,int distance_mm,int lateral_mm,int end_mm) {
  auto& s=state_;
  s.effects[s.next_effect]={kind,s.tick,s.route_id,distance_mm,lateral_mm,end_mm};
  s.next_effect=(s.next_effect+1U)%static_cast<unsigned>(effect_slots);
}
void Race::damage(int amount,int piercing) {
  auto& s=state_;
  const int shield_loss=std::min(s.shield,amount-std::min(amount,piercing));
  s.damage_taken+=shield_loss+std::min(s.hull,amount-shield_loss);
  s.shield-=shield_loss;
  s.hull=std::max(0,s.hull-(amount-shield_loss));
  s.damage_flash=36;
  emit(EffectKind::impact,s.distance_mm,s.lateral_mm);
  s.combo=0;
  s.combo_ticks=0;
  s.score=std::max(0,s.score-100);
  // Each threshold permanently removes one separately rendered module.
  constexpr std::array thresholds{90,75,60,45,30,15};
  for (int i=0;i<part_count;++i) {
    const unsigned bit=1U<<static_cast<unsigned>(i);
    if ((s.parts&bit)!=0 && s.hull<=thresholds[static_cast<std::size_t>(i)]) {
      s.parts&=~bit;
      s.debris[static_cast<std::size_t>(i)]={s.tick,s.route_id,s.distance_mm,s.lateral_mm};
    }
  }
  if (s.hull==0) { s.phase=Phase::wrecked; clear_plasma(); }
}

void Race::update_vehicles() {
  if (!course_) { return; }
  auto& s=state_;
  const auto& route=course_->route(s.route_id);
  for (std::size_t i=0;i<route.vehicles.size();++i) {
    const auto& spec=route.vehicles[i];
    const auto id=static_cast<std::size_t>(route.vehicle_offset)+i;
    auto& actor=s.vehicles[id];
    if (actor.phase==VehiclePhase::waiting && s.distance_mm+180000>=spec.distance_mm) {
      actor.phase=VehiclePhase::active;
      actor.distance_mm=spec.distance_mm;
      actor.lateral_mm=spec.lateral_mm;
    }
    if (actor.phase!=VehiclePhase::active) { continue; }
    actor.previous_distance_mm=actor.distance_mm;
    actor.previous_lateral_mm=actor.lateral_mm;
    actor.distance_mm=std::min(route.track.length_mm(),actor.distance_mm+spec.speed_mm_per_tick);
    if (actor.distance_mm==route.track.length_mm()) { actor.phase=VehiclePhase::escaped; continue; }
    ++actor.age;
    const int wave=(actor.age+static_cast<int>(id)*31)%240;
    const int triangle=wave<120 ? wave*2-120 : 360-wave*2;
    const int limit=std::max(0,route.track.half_width_mm(actor.distance_mm)-spec.half_width_mm);
    actor.lateral_mm=std::clamp(spec.lateral_mm+spec.weave_mm*triangle/120,-limit,limit);
    if (actor.contact_cooldown>0) { --actor.contact_cooldown; }
    if (spec.kind!=VehicleKind::hostile) { continue; }
    const int ahead=actor.distance_mm-s.distance_mm;
    if (actor.cooldown>0) { --actor.cooldown; }
    if (actor.warning_ticks>0) {
      if (--actor.warning_ticks==0) {
        actor.cooldown=180;
        if (ahead>4000 && ahead<160000) { emit(EffectKind::hostile_fire,actor.distance_mm,actor.aim_lateral_mm,s.distance_mm); }
        if (ahead>4000 && ahead<160000 &&
            std::abs(route.track.lateral_delta(s.lateral_mm,actor.aim_lateral_mm,s.distance_mm))<=1200) {
          ++s.hostile_hits;
          damage(18,0);
          if (s.phase==Phase::wrecked) { return; }
        }
      }
    } else if (actor.cooldown==0 && ahead>30000 && ahead<160000) {
      actor.warning_ticks=48;
      actor.aim_lateral_mm=s.lateral_mm;
    }
  }
}

void Race::collide_vehicles(int old_distance,int old_lateral) {
  if (!course_) { return; }
  auto& s=state_;
  const auto& route=course_->route(s.route_id);
  for (std::size_t i=0;i<route.vehicles.size();++i) {
    const auto& spec=route.vehicles[i];
    auto& actor=s.vehicles[static_cast<std::size_t>(route.vehicle_offset)+i];
    if (actor.phase!=VehiclePhase::active || actor.contact_cooldown>0) { continue; }
    const int before=actor.previous_distance_mm-old_distance;
    const int after=actor.distance_mm-s.distance_mm;
    if (std::min(before,after)>1100 || std::max(before,after)<-1100) { continue; }
    const int delta=before-after;
    const int fraction=delta==0 ? 1000 : std::clamp(before*1000/delta,0,1000);
    const int player_x=old_lateral+route.track.lateral_delta(old_lateral,s.lateral_mm,s.distance_mm)*fraction/1000;
    const int actor_x=actor.previous_lateral_mm+(actor.lateral_mm-actor.previous_lateral_mm)*fraction/1000;
    if (std::abs(route.track.lateral_delta(player_x,actor_x,s.distance_mm))>
        spec.half_width_mm+vehicle_half_width) { continue; }
    ++s.impacts;
    if (spec.kind==VehicleKind::traffic) {
      ++s.traffic_impacts;
      actor.contact_cooldown=90; // persistent, invulnerable traffic
    } else {
      actor.phase=VehiclePhase::destroyed;
    }
    s.speed_mm_per_tick=std::max(100,s.speed_mm_per_tick/2);
    s.boost_ticks=0;
    damage(28,8);
    if (s.phase==Phase::wrecked) { return; }
  }
}

int Race::feature_offset() const {
  return course_ ? course_->route(state_.route_id).feature_offset : 0;
}
void Race::mark_destroyed(int id) {
  const auto word=static_cast<std::size_t>(id/64);
  const auto bit=static_cast<unsigned>(id%64);
  state_.destroyed_features.at(word)|=std::uint64_t{1}<<bit;
}
void Race::clear_plasma() {
  state_.plasma={};
  state_.muzzle_flash_ticks=0;
}

void Race::fire_plasma() {
  auto& s=state_;
  const auto& track=active_track();
  const int start=std::min(track.length_mm(),s.distance_mm+plasma_muzzle_mm);
  const int remaining=std::min(plasma_range_mm-plasma_muzzle_mm,track.length_mm()-start);
  if(remaining<=0) { return; }
  auto slot=std::find_if(s.plasma.begin(),s.plasma.end(),[](const PlasmaBolt& bolt) {
    return bolt.remaining_mm==0;
  });
  if(slot==s.plasma.end()) { return; }
  *slot={s.route_id,start,start,s.lateral_mm,remaining};
  s.fire_cooldown=plasma_cooldown_ticks;
  s.muzzle_flash_ticks=4;
  ++s.shots;
}

void Race::advance_plasma() {
  auto& s=state_;
  const auto& track=active_track();
  const auto* route=course_ ? &course_->route(s.route_id) : nullptr;
  for(auto& bolt:s.plasma) {
    if(bolt.remaining_mm==0) { continue; }
    const int start=bolt.distance_mm;
    const int travel=std::min(plasma_speed_mm_per_tick,bolt.remaining_mm);
    const int end=start+travel;
    // Select the earliest swept intersection, comparing integer time fractions.
    ContactKind kind=ContactKind::none;
    int hit_index=-1,hit_num=1,hit_den=1;
    const auto consider=[&](ContactKind candidate,int index,int num,int den) {
      if(kind==ContactKind::none ||
          static_cast<std::int64_t>(num)*hit_den<static_cast<std::int64_t>(hit_num)*den) {
        kind=candidate;hit_index=index;hit_num=num;hit_den=den;
      }
    };
    int index=0;
    for(const auto& item:track.features()) {
      const int id=feature_offset()+index;
      if(item.distance_mm>end) { break; }
      if(item.distance_mm>=start && item.kind!=FeatureKind::boost && item.kind!=FeatureKind::repair &&
         !s.feature_destroyed(id) &&
         std::abs(track.lateral_delta(bolt.lateral_mm,item.lateral_mm,item.distance_mm))<=
           item.half_width_mm+plasma_radius_mm) {
        consider(ContactKind::feature,index,item.distance_mm-start,travel);
      }
      ++index;
    }
    if(route) {
      for(std::size_t i=0;i<route->vehicles.size();++i) {
        const auto& spec=route->vehicles[i];
        const auto& actor=s.vehicles[static_cast<std::size_t>(route->vehicle_offset)+i];
        if(actor.phase!=VehiclePhase::active) { continue; }
        const int before=actor.previous_distance_mm-start,after=actor.distance_mm-end;
        if(before<0 || after>0) { continue; }
        const int den=std::max(1,before-after);
        const int at=start+travel*before/den;
        const int actor_x=actor.previous_lateral_mm+
          (actor.lateral_mm-actor.previous_lateral_mm)*before/den;
        if(std::abs(track.lateral_delta(bolt.lateral_mm,actor_x,at))>spec.half_width_mm+plasma_radius_mm) {
          continue;
        }
        // Traffic wins exact ties, preventing a shot from passing through it.
        const auto candidate=spec.kind==VehicleKind::traffic ? ContactKind::traffic : ContactKind::hostile;
        if(candidate==ContactKind::traffic && kind!=ContactKind::none &&
           static_cast<std::int64_t>(before)*hit_den==static_cast<std::int64_t>(hit_num)*den) {
          kind=candidate;hit_index=static_cast<int>(i);hit_num=before;hit_den=den;
        } else { consider(candidate,static_cast<int>(i),before,den); }
      }
    }
    if(kind!=ContactKind::none) {
      const int at=start+travel*hit_num/hit_den;
      const int lateral=track.enclosed(at) ? track.wrap_lateral(bolt.lateral_mm,at) : bolt.lateral_mm;
      emit(EffectKind::plasma_impact,at,lateral);
      bolt={};
      if(kind==ContactKind::traffic) { continue; }
      int points=0;
      if(kind==ContactKind::hostile) {
        const auto i=static_cast<std::size_t>(hit_index);
        s.vehicles[static_cast<std::size_t>(route->vehicle_offset)+i].phase=VehiclePhase::destroyed;
        points=route->vehicles[i].points;
      } else {
        const auto& item=track.features()[static_cast<std::size_t>(hit_index)];
        mark_destroyed(feature_offset()+hit_index);
        points=item.points;
      }
      ++s.hits;
      ++s.destroyed;
      s.combo=std::min(5,s.combo+1);
      s.combo_ticks=tick_rate*4;
      s.score+=points*s.combo;
      continue;
    }
    bolt.previous_distance_mm=start;
    bolt.distance_mm=end;
    bolt.remaining_mm-=travel;
    if(track.enclosed(end)) { bolt.lateral_mm=track.wrap_lateral(bolt.lateral_mm,end); }
    else if(std::abs(bolt.lateral_mm)>track.half_width_mm(end)) { bolt={}; }
    if(bolt.remaining_mm==0) { bolt={}; }
  }
}

void Race::refresh_tube_grip() {
  auto& s=state_;
  const auto& track=active_track();
  if(!track.enclosed(s.distance_mm)) { s.tube_grip=false; return; }
  const int threshold=track.tube_grip_speed(s.distance_mm,s.lateral_mm,tube_);
  s.tube_grip=s.speed_mm_per_tick>=threshold-(s.tube_grip ? tube_.hysteresis : 0);
}

void Race::step(Input input) {
  auto& s = state_;
  if (s.phase==Phase::countdown) {
    ++s.tick;
    if (--s.countdown_ticks==0) {
      s.phase=Phase::racing;
      s.speed_mm_per_tick=250;
    }
    return;
  }
  if (s.phase!=Phase::racing) { return; }
  ++s.tick;
  ++s.elapsed_ticks;
  if (s.checkpoint_flash>0) { --s.checkpoint_flash; }
  if (s.timed) { --s.remaining_ticks; }
  if (s.damage_flash>0) { --s.damage_flash; }
  update_vehicles();
  if (s.phase==Phase::wrecked) { return; }
  if (s.combo_ticks>0 && --s.combo_ticks==0) { s.combo=0; }
  if (s.fire_cooldown>0) { --s.fire_cooldown; }
  if (s.muzzle_flash_ticks>0) { --s.muzzle_flash_ticks; }
  advance_plasma();
  if (input.fire && s.fire_cooldown==0) { fire_plasma(); }
  const int limit = s.boost_ticks > 0 ? boosted_limit : normal_limit;
  if (input.brake) {
    s.speed_mm_per_tick = std::max(100, s.speed_mm_per_tick - 15);
  } else if (s.speed_mm_per_tick > limit) {
    s.speed_mm_per_tick = std::max(limit, s.speed_mm_per_tick - 5);
  } else {
    s.speed_mm_per_tick = std::min(limit, s.speed_mm_per_tick + (s.boost_ticks > 0 ? 20 : 5));
  }
  if (s.boost_ticks > 0) { --s.boost_ticks; }

  // Slower craft can change lanes more sharply; high speed carries inertia.
  const int steering_limit=steering_authority(s.speed_mm_per_tick);
  const int response=std::clamp(20-s.speed_mm_per_tick/95,5,18);
  const int commanded=std::clamp(input.steering,-steering_max,steering_max)*steering_limit/steering_max;
  const int drift=active_track().lateral_drift(s.distance_mm,s.lateral_mm,s.speed_mm_per_tick);
  refresh_tube_grip();
  int desired=std::clamp(commanded+drift,-230,230);
  // At insufficient adhesion the usable driving surface is the lower 180
  // degrees. A craft already higher slides down smoothly, even against input.
  if(active_track().enclosed(s.distance_mm) && !s.tube_grip) {
    const int floor_edge=active_track().half_width_mm(s.distance_mm)/2;
    if(s.lateral_mm>floor_edge) { desired=std::min(desired,-tube_.recovery_velocity); }
    if(s.lateral_mm< -floor_edge) { desired=std::max(desired,tube_.recovery_velocity); }
  }
  s.lateral_velocity+=std::clamp(desired-s.lateral_velocity,-response,response);
  const int travel = s.speed_mm_per_tick;
  const int lateral = s.lateral_velocity;
  const int first = std::min(travel,active_track().length_mm()-s.distance_mm);
  const int first_lateral = lateral*first/travel;
  traverse(first,first_lateral);
  if (s.phase==Phase::wrecked) { return; }
  if (s.distance_mm==active_track().length_mm()) {
    const auto* route = course_ ? &course_->route(s.route_id) : nullptr;
    if (route && route->fork()) {
      const int next=s.lateral_mm<0 ? route->left : route->right;
      const auto& child=course_->route(next);
      s.route_id=next;
      s.distance_mm=0;
      s.tube_grip=false;
      clear_plasma();
      const int edge=child.track.half_width_mm(0)-vehicle_half_width;
      s.lateral_mm=std::clamp(s.lateral_mm-child.offset_mm,-edge,edge);
      if (travel>first) { traverse(travel-first,lateral-first_lateral); }
    } else {
      s.phase=Phase::finished;
      clear_plasma();
      s.score+=500;
    }
  }
  // Crossing a gate or finish on the last tick is valid.
  if (s.phase==Phase::racing && s.timed && s.remaining_ticks<=0) {
    s.phase=Phase::timed_out;
    clear_plasma();
  }
}

void Race::traverse(int travel_mm,int lateral_mm) {
  if (travel_mm<=0) { return; }
  auto& s=state_;
  const auto& track=active_track();
  const int old_lateral=s.lateral_mm;
  const int old_distance=s.distance_mm;
  const int proposed=old_lateral+lateral_mm;
  s.distance_mm=std::min(track.length_mm(),old_distance+travel_mm);
  const int edge=track.half_width_mm(s.distance_mm)-vehicle_half_width;
  s.total_distance_mm+=s.distance_mm-old_distance;
  const bool closed=track.enclosed(s.distance_mm);
  refresh_tube_grip();
  if(closed && s.tube_grip) {
    s.lateral_mm=track.wrap_lateral(proposed,s.distance_mm);
  } else if(closed) {
    const int half=track.half_width_mm(s.distance_mm);
    const int floor_edge=half/2;
    // Preserve the existing wall position when grip fails, but do not allow
    // climbing any higher until grip returns. There is no imaginary collision.
    const int lower=-std::clamp(std::max(floor_edge,-old_lateral),floor_edge,half);
    const int upper=std::clamp(std::max(floor_edge,old_lateral),floor_edge,half-1);
    s.lateral_mm=std::clamp(proposed,lower,upper);
    if(s.lateral_mm!=proposed) { s.lateral_velocity=0; }
  } else {
    s.lateral_mm=std::clamp(proposed,-edge,edge);
    if(s.lateral_mm!=proposed) {
      s.lateral_velocity=0;
      s.speed_mm_per_tick=std::max(100,s.speed_mm_per_tick-20);
    }
  }
  if (s.timed && course_) {
    for (const auto& gate:course_->route(s.route_id).checkpoints) {
      if (gate.distance_mm<=old_distance || gate.distance_mm>s.distance_mm) { continue; }
      const int before=s.remaining_ticks;
      s.remaining_ticks=std::min(rules_.max_ticks,before+gate.seconds*tick_rate);
      s.extension_ticks=s.remaining_ticks-before;
      s.checkpoint_flash=2*tick_rate;
      ++s.checkpoints;
    }
  }
  const int lateral_change=track.lateral_delta(old_lateral,s.lateral_mm,s.distance_mm);
  int feature_index=0;
  for (const auto& feature : track.features()) {
    const int id=feature_offset()+feature_index++;
    if (s.feature_destroyed(id)) { continue; }
    if (feature.distance_mm<=old_distance || feature.distance_mm>s.distance_mm) { continue; }
    const auto numerator=static_cast<std::int64_t>(lateral_change)*(feature.distance_mm-old_distance);
    const auto crossing=old_lateral+static_cast<int>(numerator/(s.distance_mm-old_distance));
    if (std::abs(track.lateral_delta(crossing,feature.lateral_mm,feature.distance_mm))>
        feature.half_width_mm+vehicle_half_width) { continue; }
    if (feature.kind==FeatureKind::repair) {
      mark_destroyed(id);
      ++s.repairs;
      s.shield=std::min(100,s.shield+45);
      s.hull=std::min(100,s.hull+25);
      s.score+=feature.points;
      emit(EffectKind::repair,s.distance_mm,s.lateral_mm);
    } else if (feature.kind==FeatureKind::boost) {
      ++s.boosts;
      s.boost_ticks=std::min(480,s.boost_ticks+240);
      s.score+=feature.points;
      emit(EffectKind::boost,s.distance_mm,s.lateral_mm);
    } else {
      ++s.impacts;
      mark_destroyed(id);
      s.speed_mm_per_tick=std::max(100,s.speed_mm_per_tick/3);
      s.boost_ticks=0;
      damage(18,6);
      refresh_tube_grip();
      if (s.phase==Phase::wrecked) { return; }
    }
  }
  collide_vehicles(old_distance,old_lateral);
  refresh_tube_grip();
}


std::uint64_t fingerprint(const State& s) {
  std::uint64_t hash = 14695981039346656037ULL;
  const auto add = [&hash](std::uint64_t value) {
    for (unsigned shift = 0; shift < 64; shift += 8) {
      hash ^= (value >> shift) & 0xffULL;
      hash *= 1099511628211ULL;
    }
  };
  add(s.tick);
  for (const int value:{s.countdown_ticks,s.remaining_ticks,s.elapsed_ticks,s.checkpoints,
       s.checkpoint_flash,s.extension_ticks,s.damage_taken}) { add(static_cast<std::uint64_t>(value)); }
  add(static_cast<std::uint64_t>(s.timed));
  add(static_cast<std::uint64_t>(s.distance_mm));
  add(static_cast<std::uint64_t>(s.route_id));
  add(static_cast<std::uint64_t>(s.total_distance_mm));
  add(static_cast<std::uint64_t>(s.lateral_mm));
  add(static_cast<std::uint64_t>(s.lateral_velocity));
  add(static_cast<std::uint64_t>(s.speed_mm_per_tick));
  add(static_cast<std::uint64_t>(s.boost_ticks));
  add(static_cast<std::uint64_t>(s.tube_grip));
  add(static_cast<std::uint64_t>(s.boosts));
  add(static_cast<std::uint64_t>(s.impacts));
  add(static_cast<std::uint64_t>(s.phase));
  add(static_cast<std::uint64_t>(s.score));
  add(static_cast<std::uint64_t>(s.combo));
  add(static_cast<std::uint64_t>(s.combo_ticks));
  add(static_cast<std::uint64_t>(s.shots));
  add(static_cast<std::uint64_t>(s.hits));
  add(static_cast<std::uint64_t>(s.destroyed));
  add(static_cast<std::uint64_t>(s.fire_cooldown));
  add(static_cast<std::uint64_t>(s.muzzle_flash_ticks));
  for(const auto& bolt:s.plasma) {
    for(const int value:{bolt.route_id,bolt.distance_mm,bolt.previous_distance_mm,bolt.lateral_mm,bolt.remaining_mm}) {
      add(static_cast<std::uint64_t>(value));
    }
  }
  for (const auto word:s.destroyed_features) { add(word); }
  for (const int value:{s.shield,s.hull,s.repairs,s.traffic_impacts,s.hostile_hits,s.damage_flash}) {
    add(static_cast<std::uint64_t>(value));
  }
  add(s.parts);
  for (const auto& part:s.debris) {
    add(part.tick);
    for (const int value:{part.route_id,part.distance_mm,part.lateral_mm}) { add(static_cast<std::uint64_t>(value)); }
  }
  add(s.next_effect);
  for (const auto& effect:s.effects) {
    add(static_cast<std::uint64_t>(effect.kind));
    add(effect.tick);
    for (const int value:{effect.route_id,effect.distance_mm,effect.lateral_mm,effect.end_mm}) { add(static_cast<std::uint64_t>(value)); }
  }
  for (const auto& actor:s.vehicles) {
    add(static_cast<std::uint64_t>(actor.phase));
    for (const int value:{actor.distance_mm,actor.previous_distance_mm,actor.lateral_mm,
       actor.previous_lateral_mm,actor.age,actor.warning_ticks,actor.cooldown,
       actor.contact_cooldown,actor.aim_lateral_mm}) { add(static_cast<std::uint64_t>(value)); }
  }
  return hash;
}
State replay(const Track& track, std::span<const Input> inputs, RunRules rules,TubeGripTuning tube) {
  Race race(track,rules,tube);
  for (const auto input : inputs) { race.step(input); }
  return race.state();
}
State replay(const Course& course, std::span<const Input> inputs, RunRules rules,TubeGripTuning tube) {
  Race race(course,rules,tube);
  for (const auto input : inputs) { race.step(input); }
  return race.state();
}

RenderPosition interpolate(const Course& course,const State& previous,const State& current,double alpha) {
  alpha=std::clamp(alpha,0.0,1.0);
  if (previous.route_id==current.route_id) {
    const auto& track=course.route(current.route_id).track;
    return {current.route_id,std::lerp(static_cast<double>(previous.distance_mm),
                                      static_cast<double>(current.distance_mm),alpha),
            static_cast<double>(previous.lateral_mm)+alpha*static_cast<double>(
                track.lateral_delta(previous.lateral_mm,current.lateral_mm,current.distance_mm)),alpha};
  }
  const auto& old=course.route(previous.route_id);
  const auto& next=course.route(current.route_id);
  const double distance=std::lerp(static_cast<double>(previous.total_distance_mm),
                                 static_cast<double>(current.total_distance_mm),alpha);
  const double lateral=std::lerp(static_cast<double>(previous.lateral_mm),
                                static_cast<double>(current.lateral_mm+next.offset_mm),alpha);
  if (distance<static_cast<double>(next.start_mm)) {
    return {previous.route_id,distance-static_cast<double>(old.start_mm),lateral,alpha};
  }
  return {current.route_id,distance-static_cast<double>(next.start_mm),
          lateral-static_cast<double>(next.offset_mm),alpha};
}

}
