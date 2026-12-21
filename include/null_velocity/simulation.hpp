#pragma once

#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

namespace simulation {
constexpr int tick_rate = 120;

struct Vec3 {
  double x{}, y{}, z{};
};
Vec3 operator+(Vec3 a, Vec3 b);
Vec3 operator-(Vec3 a, Vec3 b);
Vec3 operator*(Vec3 a, double scale);
double dot(Vec3 a, Vec3 b);

struct Frame {
  Vec3 center, forward, right, up;
  double sweep_radians{}, width_m{};
  Vec3 surface(double lateral, double height = 0.0) const;
  Vec3 surface_right(double lateral) const;
  Vec3 surface_up(double lateral) const;
};

struct SegmentSpec {
  int length_mm, turn_degrees, bank_degrees;
  int pitch_degrees{}, sweep_degrees{}; // endpoint grade and cross-section arc
};
enum class FeatureKind { boost, barrier };
struct Feature {
  FeatureKind kind;
  int distance_mm, lateral_mm, half_width_mm;
};

struct TrackOrigin { Vec3 center{}; double heading{}; };

// Immutable geometry. Distances are in millimeters, world coordinates in meters.
class Track {
public:
  Track(int width_mm, std::span<const SegmentSpec> segments,
        std::span<const Feature> features, TrackOrigin origin = {});
  [[nodiscard]] Frame sample(double distance_mm) const;
  [[nodiscard]] bool enclosed(int distance_mm) const;
  [[nodiscard]] int wrap_lateral(int lateral_mm) const;
  [[nodiscard]] int lateral_delta(int from_mm, int to_mm, int distance_mm) const;
  [[nodiscard]] int length_mm() const { return length_mm_; }
  [[nodiscard]] int half_width_mm() const { return width_mm_ / 2; }
  [[nodiscard]] std::span<const Feature> features() const { return features_; }

private:
  struct Segment {
    SegmentSpec spec;
    int start_mm;
    Vec3 origin;
    double heading, initial_bank, initial_pitch;
    int initial_sweep;
  };
  [[nodiscard]] const Segment& locate(double distance_mm) const;
  int width_mm_, length_mm_{};
  std::vector<Segment> segments_;
  std::vector<Feature> features_;
};

// A rooted, directed split tree. Joins currently require flat, open parent exits.
struct RouteSpec {
  std::string_view name;
  int width_mm;
  std::span<const SegmentSpec> segments;
  std::span<const Feature> features;
  int left{-1}, right{-1};
};
struct Route {
  std::string_view name;
  Track track;
  int parent{-1}, left{-1}, right{-1};
  int start_mm{}, offset_mm{}; // cumulative distance and lateral position at parent exit
  [[nodiscard]] bool fork() const { return left >= 0; }
};
class Course {
public:
  explicit Course(std::span<const RouteSpec> specs);
  [[nodiscard]] const Route& route(int id) const;
  [[nodiscard]] std::span<const Route> routes() const { return routes_; }
private:
  std::vector<Route> routes_;
};
Course make_course();

constexpr int steering_max = 1000;
struct Input {
  int steering{}; // signed analog command in [-steering_max, steering_max]
  bool brake{};
};
enum class Phase { racing, finished };
struct State {
  std::uint64_t tick{};
  int distance_mm{}, lateral_mm{}, lateral_velocity{}; // current route coordinates
  int route_id{}, total_distance_mm{};
  int speed_mm_per_tick{250};
  int boost_ticks{};
  int boosts{}, impacts{};
  Phase phase{Phase::racing};
  bool operator==(const State&) const = default;
};

class Race {
public:
  explicit Race(const Track& track) : track_(&track) {}
  explicit Race(const Course& course) : course_(&course) {}
  void step(Input input);
  [[nodiscard]] const State& state() const { return state_; }
  void reset() { state_ = {}; }
private:
  const Track* track_{};
  const Course* course_{};
  [[nodiscard]] const Track& active_track() const;
  void traverse(int travel_mm, int lateral_mm);
  State state_;
};

// Stable field-wise FNV-1a fingerprint; no padding or floating point.
std::uint64_t fingerprint(const State& state);
State replay(const Track& track, std::span<const Input> inputs);
State replay(const Course& course, std::span<const Input> inputs);
struct RenderPosition { int route_id{}; double distance_mm{}, lateral_mm{}; };
RenderPosition interpolate(const Course& course, const State& previous,
                           const State& current, double alpha);
}
