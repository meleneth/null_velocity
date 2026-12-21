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
             std::span<const Feature> features)
    : width_mm_(width_mm), features_(features.begin(), features.end()) {
  if (width_mm < 4000 || width_mm > 40000 || width_mm%2 != 0 || segments.empty()) {
    throw std::invalid_argument("invalid track width or empty track");
  }
  Vec3 origin{};
  double heading = 0.0, bank = 0.0, pitch = 0.0;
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
  int previous = 0;
  for (const auto& feature : features_) {
    if (feature.distance_mm <= previous || feature.distance_mm >= length_mm_ ||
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

Track make_course() {
  static_assert(generated::tracks::schema_version == 2);
  return {generated::tracks::width_mm, generated::tracks::segments, generated::tracks::features};
}

void Race::step(Input input) {
  if (state_.phase == Phase::finished) { return; }
  auto& s = state_;
  ++s.tick;
  const int limit = s.boost_ticks > 0 ? boosted_limit : normal_limit;
  if (input.brake) {
    s.speed_mm_per_tick = std::max(100, s.speed_mm_per_tick - 15);
  } else if (s.speed_mm_per_tick > limit) {
    s.speed_mm_per_tick = std::max(limit, s.speed_mm_per_tick - 5);
  } else {
    s.speed_mm_per_tick = std::min(limit, s.speed_mm_per_tick + (s.boost_ticks > 0 ? 20 : 5));
  }
  if (s.boost_ticks > 0) { --s.boost_ticks; }

  const int old_lateral = s.lateral_mm;
  const int desired = std::clamp(input.steering, -steering_max, steering_max) * 145 / steering_max;
  s.lateral_velocity += std::clamp(desired - s.lateral_velocity, -12, 12);
  const int edge = track_.half_width_mm() - vehicle_half_width;
  const int proposed = s.lateral_mm + s.lateral_velocity;
  const int old_distance = s.distance_mm;
  s.distance_mm = std::min(track_.length_mm(), old_distance + s.speed_mm_per_tick);
  const bool closed = track_.enclosed(s.distance_mm);
  s.lateral_mm = closed ? track_.wrap_lateral(proposed) : std::clamp(proposed, -edge, edge);
  if (!closed && s.lateral_mm != proposed) {
    s.lateral_velocity = 0;
    s.speed_mm_per_tick = std::max(100, s.speed_mm_per_tick - 20);
  }

  const int lateral_change = track_.lateral_delta(old_lateral,s.lateral_mm,s.distance_mm);
  for (const auto& feature : track_.features()) {
    if (feature.distance_mm <= old_distance || feature.distance_mm > s.distance_mm) { continue; }
    // Interpolate lateral position at the exact longitudinal crossing, using integers.
    const auto numerator = static_cast<std::int64_t>(lateral_change) *
                           (feature.distance_mm - old_distance);
    const auto lateral = old_lateral + static_cast<int>(numerator / (s.distance_mm - old_distance));
    if (std::abs(track_.lateral_delta(lateral,feature.lateral_mm,feature.distance_mm)) > feature.half_width_mm + vehicle_half_width) { continue; }
    if (feature.kind == FeatureKind::boost) {
      ++s.boosts;
      s.boost_ticks = 240;
    } else {
      ++s.impacts;
      s.speed_mm_per_tick = std::max(100, s.speed_mm_per_tick / 3);
      s.boost_ticks = 0;
    }
  }
  if (s.distance_mm == track_.length_mm()) { s.phase = Phase::finished; }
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
  add(static_cast<std::uint64_t>(s.lateral_mm));
  add(static_cast<std::uint64_t>(s.lateral_velocity));
  add(static_cast<std::uint64_t>(s.speed_mm_per_tick));
  add(static_cast<std::uint64_t>(s.boost_ticks));
  add(static_cast<std::uint64_t>(s.boosts));
  add(static_cast<std::uint64_t>(s.impacts));
  add(static_cast<std::uint64_t>(s.phase));
  return hash;
}
State replay(const Track& track, std::span<const Input> inputs) {
  Race race(track);
  for (const auto input : inputs) { race.step(input); }
  return race.state();
}
}
