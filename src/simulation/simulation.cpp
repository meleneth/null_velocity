#include "null_velocity/simulation.hpp"
#include "tracks.hpp"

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
  if (width_mm < 4000 || width_mm > 40000 || width_mm%2 != 0 || segments.empty()) {
    throw std::invalid_argument("invalid track width or empty track");
  }
  Vec3 origin = anchor.center;
  double heading = anchor.heading, bank = 0.0, pitch = 0.0;
  int sweep = 0;
  for (const auto& spec : segments) {
    const double turn = static_cast<double>(spec.turn_degrees) * radians;
    const double next_pitch = static_cast<double>(spec.pitch_degrees)*radians;
    const double climb = next_pitch-pitch;
    if (spec.length_mm < 10000 || spec.length_mm > 500000 ||
        spec.turn_degrees < -120 || spec.turn_degrees > 120 ||
        spec.bank_degrees < -65 || spec.bank_degrees > 65 ||
        spec.pitch_degrees < -45 || spec.pitch_degrees > 45 ||
        spec.sweep_degrees < 0 || spec.sweep_degrees > 360 ||
        std::hypot(turn,climb) * static_cast<double>(width_mm) >=
            2.0 * static_cast<double>(spec.length_mm) ||
        length_mm_ > 100000000 - spec.length_mm) {
      throw std::invalid_argument("invalid track segment");
    }
    segments_.push_back({spec, length_mm_, origin, heading, bank, pitch, sweep});
    origin = advance(origin, heading, turn, pitch, climb,
                     static_cast<double>(spec.length_mm)/1000.0, 1.0);
    pitch = next_pitch;
    sweep = spec.sweep_degrees;
    heading += turn;
    bank = static_cast<double>(spec.bank_degrees) * radians;
    length_mm_ += spec.length_mm;
  }
  if (features_.size()>static_cast<std::size_t>(max_features)) { throw std::invalid_argument("too many features"); }
  int previous = 0;
  for (const auto& feature : features_) {
    if (feature.distance_mm <= previous || feature.distance_mm >= length_mm_ || feature.points<0 || feature.points>10000 ||
        feature.half_width_mm <= 0 || feature.half_width_mm > half_width_mm() ||
        feature.lateral_mm < -half_width_mm() + feature.half_width_mm ||
        feature.lateral_mm > half_width_mm() - feature.half_width_mm) {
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

int Track::wrap_lateral(int lateral_mm) const {
  int result = lateral_mm % width_mm_;
  if (result >= half_width_mm()) { result -= width_mm_; }
  if (result < -half_width_mm()) { result += width_mm_; }
  return result;
}

int Track::lateral_delta(int from_mm, int to_mm, int distance_mm) const {
  const int delta = to_mm - from_mm;
  return enclosed(distance_mm) ? wrap_lateral(delta) : delta;
}

Frame Track::sample(double distance_mm) const {
  const double distance = std::clamp(distance_mm, 0.0, static_cast<double>(length_mm_));
  const auto& segment = locate(distance);
  const double t = (distance - static_cast<double>(segment.start_mm)) /
                   static_cast<double>(segment.spec.length_mm);
  const double turn = static_cast<double>(segment.spec.turn_degrees) * radians;
  const double heading = segment.heading + turn * t;
  const double bank = std::lerp(segment.initial_bank,
      static_cast<double>(segment.spec.bank_degrees) * radians, t);
  const double climb = static_cast<double>(segment.spec.pitch_degrees)*radians-segment.initial_pitch;
  const double pitch = segment.initial_pitch+climb*t;
  const double sweep = std::lerp(static_cast<double>(segment.initial_sweep),
                                 static_cast<double>(segment.spec.sweep_degrees), t)*radians;
  const Vec3 forward{std::sin(heading)*std::cos(pitch), std::sin(pitch),
                     std::cos(heading)*std::cos(pitch)};
  const Vec3 flat_right{std::cos(heading), 0.0, -std::sin(heading)};
  const Vec3 vertical{-std::sin(heading)*std::sin(pitch),std::cos(pitch),
                      -std::cos(heading)*std::sin(pitch)};
  return {advance(segment.origin, segment.heading, turn, segment.initial_pitch, climb,
                  static_cast<double>(segment.spec.length_mm)/1000.0, t),
          forward, flat_right * std::cos(bank) + vertical * std::sin(bank),
          vertical * std::cos(bank) - flat_right * std::sin(bank),
          sweep, static_cast<double>(width_mm_)/1000.0};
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
    if (exit.bank_degrees!=0 || exit.pitch_degrees!=0 || exit.sweep_degrees!=0 ||
        spec.width_mm<8000 || spec.width_mm%4!=0) {
      throw std::invalid_argument("fork requires flat open exit and two equal-width children");
    }
    for (const int child : {spec.left,spec.right}) {
      const auto index = static_cast<std::size_t>(child);
      if (parents[index]!=-1 || specs[index].width_mm!=spec.width_mm/2) {
        throw std::invalid_argument("route has multiple parents or incorrect fork width");
      }
      parents[index]=i;
      offsets[index]=child==spec.left ? -spec.width_mm/4 : spec.width_mm/4;
      const auto& child_segments=specs[index].segments;
      if (child_segments.empty() ||
          (child==spec.left ? child_segments.front().turn_degrees>=0 :
                              child_segments.front().turn_degrees<=0)) {
        throw std::invalid_argument("fork children must first turn away from the center seam");
      }
    }
  }
  routes_.reserve(specs.size());
  int feature_offset=0;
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
    routes_.push_back({spec.name,Track(spec.width_mm,spec.segments,spec.features,anchor),
                       parent,spec.left,spec.right,start,offsets[index],feature_offset});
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
  static_assert(generated::tracks::schema_version == 4);
  return Course(generated::tracks::routes);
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

int pulse_target(const Track& track,const State& state,int offset) {
  int index=0;
  for (const auto& item:track.features()) {
    const int id=offset+index++;
    if (item.distance_mm<=state.distance_mm || item.kind==FeatureKind::boost ||
        state.feature_destroyed(id)) { continue; }
    if (item.distance_mm-state.distance_mm>pulse_range_mm) { break; }
    const int delta=track.lateral_delta(state.lateral_mm,item.lateral_mm,item.distance_mm);
    if (std::abs(delta)<=item.half_width_mm+200) { return index-1; }
  }
  return -1;
}

int Race::feature_offset() const {
  return course_ ? course_->route(state_.route_id).feature_offset : 0;
}
void Race::mark_destroyed(int id) {
  const auto word=static_cast<std::size_t>(id/64);
  const auto bit=static_cast<unsigned>(id%64);
  state_.destroyed_features.at(word)|=std::uint64_t{1}<<bit;
}
void Race::fire_pulse() {
  auto& s=state_;
  const auto& track=active_track();
  s.fire_cooldown=pulse_cooldown_ticks;
  s.beam_ticks=5;
  s.beam_lateral_mm=s.lateral_mm;
  s.beam_end_mm=std::min(track.length_mm(),s.distance_mm+pulse_range_mm);
  s.beam_hit=false;
  ++s.shots;
  const int hit=pulse_target(track,s,feature_offset());
  if (hit<0) { return; }
  const auto& item=track.features()[static_cast<std::size_t>(hit)];
  mark_destroyed(feature_offset()+hit);
  s.beam_end_mm=item.distance_mm;
  s.beam_hit=true;
  ++s.hits;
  ++s.destroyed;
  s.combo=std::min(5,s.combo+1);
  s.combo_ticks=tick_rate*4;
  s.score+=item.points*s.combo;
}

void Race::step(Input input) {
  if (state_.phase == Phase::finished) { return; }
  auto& s = state_;
  ++s.tick;
  if (s.combo_ticks>0 && --s.combo_ticks==0) { s.combo=0; }
  if (s.fire_cooldown>0) { --s.fire_cooldown; }
  if (s.beam_ticks>0) { --s.beam_ticks; }
  if (input.fire && s.fire_cooldown==0) { fire_pulse(); }
  const int limit = s.boost_ticks > 0 ? boosted_limit : normal_limit;
  if (input.brake) {
    s.speed_mm_per_tick = std::max(100, s.speed_mm_per_tick - 15);
  } else if (s.speed_mm_per_tick > limit) {
    s.speed_mm_per_tick = std::max(limit, s.speed_mm_per_tick - 5);
  } else {
    s.speed_mm_per_tick = std::min(limit, s.speed_mm_per_tick + (s.boost_ticks > 0 ? 20 : 5));
  }
  if (s.boost_ticks > 0) { --s.boost_ticks; }

  const int desired = std::clamp(input.steering, -steering_max, steering_max) * 145 / steering_max;
  s.lateral_velocity += std::clamp(desired - s.lateral_velocity, -12, 12);
  const int travel = s.speed_mm_per_tick;
  const int lateral = s.lateral_velocity;
  const int first = std::min(travel,active_track().length_mm()-s.distance_mm);
  const int first_lateral = lateral*first/travel;
  traverse(first,first_lateral);
  if (s.distance_mm==active_track().length_mm()) {
    const auto* route = course_ ? &course_->route(s.route_id) : nullptr;
    if (route && route->fork()) {
      const int next=s.lateral_mm<0 ? route->left : route->right;
      const auto& child=course_->route(next);
      s.route_id=next;
      s.distance_mm=0;
      s.beam_ticks=0;
      const int edge=child.track.half_width_mm()-vehicle_half_width;
      s.lateral_mm=std::clamp(s.lateral_mm-child.offset_mm,-edge,edge);
      if (travel>first) { traverse(travel-first,lateral-first_lateral); }
    } else {
      s.phase=Phase::finished;
      s.beam_ticks=0;
      s.score+=500;
    }
  }
}

void Race::traverse(int travel_mm,int lateral_mm) {
  if (travel_mm<=0) { return; }
  auto& s=state_;
  const auto& track=active_track();
  const int old_lateral=s.lateral_mm;
  const int old_distance=s.distance_mm;
  const int edge=track.half_width_mm()-vehicle_half_width;
  const int proposed=old_lateral+lateral_mm;
  s.distance_mm=std::min(track.length_mm(),old_distance+travel_mm);
  s.total_distance_mm+=s.distance_mm-old_distance;
  const bool closed=track.enclosed(s.distance_mm);
  s.lateral_mm=closed ? track.wrap_lateral(proposed) : std::clamp(proposed,-edge,edge);
  if (!closed && s.lateral_mm!=proposed) {
    s.lateral_velocity=0;
    s.speed_mm_per_tick=std::max(100,s.speed_mm_per_tick-20);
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
    if (feature.kind==FeatureKind::boost) {
      ++s.boosts;
      s.boost_ticks=240;
      s.score+=feature.points;
    } else {
      ++s.impacts;
      mark_destroyed(id);
      s.combo=0;
      s.combo_ticks=0;
      s.score=std::max(0,s.score-100);
      s.speed_mm_per_tick=std::max(100,s.speed_mm_per_tick/3);
      s.boost_ticks=0;
    }
  }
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
  add(static_cast<std::uint64_t>(s.distance_mm));
  add(static_cast<std::uint64_t>(s.route_id));
  add(static_cast<std::uint64_t>(s.total_distance_mm));
  add(static_cast<std::uint64_t>(s.lateral_mm));
  add(static_cast<std::uint64_t>(s.lateral_velocity));
  add(static_cast<std::uint64_t>(s.speed_mm_per_tick));
  add(static_cast<std::uint64_t>(s.boost_ticks));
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
  add(static_cast<std::uint64_t>(s.beam_ticks));
  add(static_cast<std::uint64_t>(s.beam_end_mm));
  add(static_cast<std::uint64_t>(s.beam_lateral_mm));
  add(static_cast<std::uint64_t>(s.beam_hit));
  for (const auto word:s.destroyed_features) { add(word); }
  return hash;
}
State replay(const Track& track, std::span<const Input> inputs) {
  Race race(track);
  for (const auto input : inputs) { race.step(input); }
  return race.state();
}
State replay(const Course& course, std::span<const Input> inputs) {
  Race race(course);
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
                track.lateral_delta(previous.lateral_mm,current.lateral_mm,current.distance_mm))};
  }
  const auto& old=course.route(previous.route_id);
  const auto& next=course.route(current.route_id);
  const double distance=std::lerp(static_cast<double>(previous.total_distance_mm),
                                 static_cast<double>(current.total_distance_mm),alpha);
  const double lateral=std::lerp(static_cast<double>(previous.lateral_mm),
                                static_cast<double>(current.lateral_mm+next.offset_mm),alpha);
  if (distance<static_cast<double>(next.start_mm)) {
    return {previous.route_id,distance-static_cast<double>(old.start_mm),lateral};
  }
  return {current.route_id,distance-static_cast<double>(next.start_mm),
          lateral-static_cast<double>(next.offset_mm)};
}

}
