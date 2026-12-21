#pragma once

#include <cstdint>
#include <span>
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
  Vec3 surface(double lateral, double height = 0.0) const;
};

struct SegmentSpec {
  int length_mm, turn_degrees, bank_degrees;
};
enum class FeatureKind { boost, barrier };
struct Feature {
  FeatureKind kind;
  int distance_mm, lateral_mm, half_width_mm;
};

// Immutable geometry. Distances are in millimeters, world coordinates in meters.
class Track {
public:
  Track(int width_mm, std::span<const SegmentSpec> segments,
        std::span<const Feature> features);
  [[nodiscard]] Frame sample(double distance_mm) const;
  [[nodiscard]] int length_mm() const { return length_mm_; }
  [[nodiscard]] int half_width_mm() const { return width_mm_ / 2; }
  [[nodiscard]] std::span<const Feature> features() const { return features_; }

private:
  struct Segment {
    SegmentSpec spec;
    int start_mm;
    Vec3 origin;
    double heading, initial_bank;
  };
  int width_mm_, length_mm_{};
  std::vector<Segment> segments_;
  std::vector<Feature> features_;
};

Track make_course();

struct Input {
  int steering{}; // -1, 0, +1
  bool brake{};
};
enum class Phase { racing, finished };
struct State {
  std::uint64_t tick{};
  int distance_mm{}, lateral_mm{}, lateral_velocity{};
  int speed_mm_per_tick{250};
  int boost_ticks{};
  int boosts{}, impacts{};
  Phase phase{Phase::racing};
  bool operator==(const State&) const = default;
};

class Race {
public:
  explicit Race(const Track& track) : track_(track) {}
  void step(Input input);
  [[nodiscard]] const State& state() const { return state_; }
  void reset() { state_ = {}; }
private:
  const Track& track_;
  State state_;
};

// Stable field-wise FNV-1a fingerprint; no padding or floating point.
std::uint64_t fingerprint(const State& state);
State replay(const Track& track, std::span<const Input> inputs);
}
