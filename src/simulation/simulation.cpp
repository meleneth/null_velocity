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

Vec3 advance(Vec3 origin, double heading, double turn, double length, double t) {
  if (turn == 0.0) {
    return origin + Vec3{std::sin(heading), 0.0, std::cos(heading)} * (length * t);
  }
  const double end = heading + turn * t;
  const double radius = length / turn;
  return origin + Vec3{radius * (std::cos(heading) - std::cos(end)), 0.0,
                       radius * (std::sin(end) - std::sin(heading))};
}
}

Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec3 operator*(Vec3 a, double scale) { return {a.x * scale, a.y * scale, a.z * scale}; }
double dot(Vec3 a, Vec3 b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
Vec3 Frame::surface(double lateral, double height) const {
  return center + right * lateral + up * height;
}

Track::Track(int width_mm, std::span<const SegmentSpec> segments,
             std::span<const Feature> features)
    : width_mm_(width_mm), features_(features.begin(), features.end()) {
  if (width_mm < 4000 || width_mm > 40000 || segments.empty()) {
    throw std::invalid_argument("invalid track width or empty track");
  }
  Vec3 origin{};
  double heading = 0.0, bank = 0.0;
  for (const auto& spec : segments) {
    const double turn = static_cast<double>(spec.turn_degrees) * radians;
    if (spec.length_mm < 10000 || spec.length_mm > 500000 ||
        spec.turn_degrees < -120 || spec.turn_degrees > 120 ||
        spec.bank_degrees < -65 || spec.bank_degrees > 65 ||
        std::abs(turn) * static_cast<double>(width_mm) >=
            2.0 * static_cast<double>(spec.length_mm) ||
        length_mm_ > 100000000 - spec.length_mm) {
      throw std::invalid_argument("invalid track segment");
    }
    segments_.push_back({spec, length_mm_, origin, heading, bank});
    origin = advance(origin, heading, turn, static_cast<double>(spec.length_mm)/1000.0, 1.0);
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

Frame Track::sample(double distance_mm) const {
  const double distance = std::clamp(distance_mm, 0.0, static_cast<double>(length_mm_));
  const auto found = std::upper_bound(segments_.begin(), segments_.end(), distance,
    [](double value, const Segment& segment) { return value < static_cast<double>(segment.start_mm); });
  const auto& segment = *(found - 1);
  const double t = (distance - static_cast<double>(segment.start_mm)) /
                   static_cast<double>(segment.spec.length_mm);
  const double turn = static_cast<double>(segment.spec.turn_degrees) * radians;
  const double heading = segment.heading + turn * t;
  const double bank = std::lerp(segment.initial_bank,
      static_cast<double>(segment.spec.bank_degrees) * radians, t);
  const Vec3 forward{std::sin(heading), 0.0, std::cos(heading)};
  const Vec3 flat_right{std::cos(heading), 0.0, -std::sin(heading)};
  const Vec3 vertical{0.0, 1.0, 0.0};
  return {advance(segment.origin, segment.heading, turn,
                  static_cast<double>(segment.spec.length_mm)/1000.0, t),
          forward, flat_right * std::cos(bank) + vertical * std::sin(bank),
          vertical * std::cos(bank) - flat_right * std::sin(bank)};
}

Track make_course() {
  static_assert(generated::tracks::schema_version == 1);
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
  const int desired = std::clamp(input.steering, -1, 1) * 145;
  s.lateral_velocity += std::clamp(desired - s.lateral_velocity, -12, 12);
  const int edge = track_.half_width_mm() - vehicle_half_width;
  const int proposed = s.lateral_mm + s.lateral_velocity;
  s.lateral_mm = std::clamp(proposed, -edge, edge);
  if (s.lateral_mm != proposed) {
    s.lateral_velocity = 0;
    s.speed_mm_per_tick = std::max(100, s.speed_mm_per_tick - 20);
  }

  const int old_distance = s.distance_mm;
  s.distance_mm = std::min(track_.length_mm(), old_distance + s.speed_mm_per_tick);
  for (const auto& feature : track_.features()) {
    if (feature.distance_mm <= old_distance || feature.distance_mm > s.distance_mm) { continue; }
    // Interpolate lateral position at the exact longitudinal crossing, using integers.
    const auto numerator = static_cast<std::int64_t>(s.lateral_mm - old_lateral) *
                           (feature.distance_mm - old_distance);
    const auto lateral = old_lateral + static_cast<int>(numerator / (s.distance_mm - old_distance));
    if (std::abs(lateral - feature.lateral_mm) > feature.half_width_mm + vehicle_half_width) { continue; }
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
