#pragma once

#include <array>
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
  int width_mm{}; // endpoint width, zero inherits preceding width
};
enum class FeatureKind { boost, barrier, target, repair };
constexpr int small_width_mm=16000, medium_width_mm=24000, big_width_mm=48000;
constexpr int max_features = 1024;
constexpr int plasma_range_mm = 80000;
constexpr int plasma_cooldown_ticks = 12;
constexpr int plasma_speed_mm_per_tick = 3200;
constexpr int plasma_radius_mm = 350;
constexpr int plasma_muzzle_mm = 1800;
constexpr int plasma_slots = 1 + plasma_range_mm / (plasma_speed_mm_per_tick * plasma_cooldown_ticks);
struct Feature {
  FeatureKind kind;
  int distance_mm, lateral_mm, half_width_mm;
  int points{};
};

struct TrackOrigin { Vec3 center{}; double heading{}; };

// Speeds are millimeters per 120 Hz tick. Normal maximum is 1050, boost 1500.
struct TubeGripTuning {
  int engage_speed{1100};
  int corner_bias{500}; // full-strength inner-wall penalty; outside assistance is bounded
  int hysteresis{40};
  int recovery_velocity{160}; // downhill slide when no longer attached
};

// Immutable geometry. Distances are in millimeters, world coordinates in meters.
class Track {
public:
  Track(int width_mm, std::span<const SegmentSpec> segments,
        std::span<const Feature> features, TrackOrigin origin = {});
  [[nodiscard]] Frame sample(double distance_mm) const;
  [[nodiscard]] bool enclosed(int distance_mm) const;
  // Uncorrected lateral slip from local curvature, banking and speed (mm/tick).
  [[nodiscard]] int lateral_drift(int distance_mm, int lateral_mm, int speed_mm_per_tick) const;
  [[nodiscard]] int tube_grip_speed(int distance_mm,int lateral_mm,TubeGripTuning tuning = {}) const;
  [[nodiscard]] int wrap_lateral(int lateral_mm,int distance_mm=0) const;
  [[nodiscard]] int lateral_delta(int from_mm, int to_mm, int distance_mm) const;
  [[nodiscard]] int length_mm() const { return length_mm_; }
  [[nodiscard]] int half_width_mm() const { return width_mm_ / 2; }
  [[nodiscard]] int half_width_mm(int distance_mm) const;
  [[nodiscard]] std::span<const Feature> features() const { return features_; }

private:
  struct Segment {
    SegmentSpec spec;
    int start_mm;
    Vec3 origin;
    double heading;
    int initial_bank, initial_pitch, initial_sweep, initial_width;
  };
  [[nodiscard]] const Segment& locate(double distance_mm) const;
  int width_mm_, length_mm_{};
  std::vector<Segment> segments_;
  std::vector<Feature> features_;
};

enum class VehicleKind { traffic, hostile };
struct VehicleSpec {
  VehicleKind kind;
  int distance_mm, lateral_mm, half_width_mm, speed_mm_per_tick, weave_mm, points;
};
constexpr int max_vehicles=128;
enum class VehiclePhase { waiting, active, escaped, destroyed };
struct VehicleState {
  VehiclePhase phase{VehiclePhase::waiting};
  int distance_mm{}, previous_distance_mm{}, lateral_mm{}, previous_lateral_mm{}, age{};
  int warning_ticks{}, cooldown{}, contact_cooldown{}, aim_lateral_mm{};
  bool operator==(const VehicleState&) const = default;
};

enum class Theme { relay, furnace, copper, prism, sky };

// A rooted, directed split tree. Joins currently require flat, open parent exits.
struct Checkpoint { int distance_mm, seconds; };
struct RouteSpec {
  std::string_view name;
  int width_mm;
  std::span<const SegmentSpec> segments;
  std::span<const Feature> features;
  int left{-1}, right{-1};
  std::span<const VehicleSpec> vehicles{};
  Theme theme{Theme::relay};
  std::span<const Checkpoint> checkpoints{};
};
struct Route {
  std::string_view name;
  Track track;
  int parent{-1}, left{-1}, right{-1};
  int start_mm{}, offset_mm{}; // cumulative distance and lateral position at parent exit
  int feature_offset{}; // stable global index of the first authored feature
  int vehicle_offset{};
  std::vector<VehicleSpec> vehicles;
  Theme theme{Theme::relay};
  std::vector<Checkpoint> checkpoints;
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
Course make_handling_course();

constexpr int steering_max = 1000;
struct Input {
  int steering{}; // signed analog command in [-steering_max, steering_max]
  bool brake{};
  bool fire{};
};
enum class Phase { racing, finished, wrecked, countdown, timed_out };
struct RunRules {
  int countdown_ticks{}, initial_ticks{}, max_ticks{};
};
constexpr RunRules arcade_rules{3*tick_rate, 18*tick_rate, 30*tick_rate};
enum class Grade { none, c, b, a, s };
constexpr int part_count=6;
constexpr unsigned all_parts=(1U<<part_count)-1U;
struct DetachedPart {
  std::uint64_t tick{};
  int route_id{},distance_mm{},lateral_mm{};
  bool operator==(const DetachedPart&) const = default;
};
enum class EffectKind { none, blast, impact, boost, repair, hostile_fire, plasma_impact };
struct Effect {
  EffectKind kind{EffectKind::none};
  std::uint64_t tick{};
  int route_id{},distance_mm{},lateral_mm{},end_mm{};
  bool operator==(const Effect&) const = default;
};
constexpr int effect_slots=48;
struct PlasmaBolt {
  int route_id{}, distance_mm{}, previous_distance_mm{}, lateral_mm{}, remaining_mm{};
  bool operator==(const PlasmaBolt&) const = default;
};
struct State {
  std::uint64_t tick{};
  int distance_mm{}, lateral_mm{}, lateral_velocity{}; // current route coordinates
  int route_id{}, total_distance_mm{};
  int speed_mm_per_tick{250};
  int boost_ticks{};
  bool tube_grip{};
  int boosts{}, impacts{};
  int countdown_ticks{}, remaining_ticks{}, elapsed_ticks{};
  int checkpoints{}, checkpoint_flash{}, extension_ticks{}, damage_taken{};
  bool timed{};
  int score{}, combo{}, combo_ticks{};
  int shots{}, hits{}, destroyed{};
  int fire_cooldown{}, muzzle_flash_ticks{};
  std::array<PlasmaBolt,plasma_slots> plasma{};
  int shield{100}, hull{100}, repairs{}, traffic_impacts{}, hostile_hits{};
  unsigned parts{all_parts};
  int damage_flash{};
  std::array<DetachedPart,part_count> debris{};
  std::array<Effect,effect_slots> effects{};
  unsigned next_effect{};
  std::array<VehicleState,max_vehicles> vehicles{};
  std::array<std::uint64_t,max_features/64> destroyed_features{};
  [[nodiscard]] bool feature_destroyed(int feature_id) const;
  Phase phase{Phase::racing};
  bool operator==(const State&) const = default;
};

class Race {
public:
  explicit Race(const Track& track, RunRules rules = {}, TubeGripTuning tube = {});
  explicit Race(const Course& course, RunRules rules = {}, TubeGripTuning tube = {});
  void step(Input input);
  [[nodiscard]] const State& state() const { return state_; }
  void reset();
private:
  const Track* track_{};
  const Course* course_{};
  [[nodiscard]] const Track& active_track() const;
  void traverse(int travel_mm, int lateral_mm);
  void refresh_tube_grip();
  [[nodiscard]] int feature_offset() const;
  void fire_plasma();
  void advance_plasma();
  void clear_plasma();
  void mark_destroyed(int feature_id);
  void update_vehicles();
  void collide_vehicles(int old_distance,int old_lateral);
  void damage(int amount,int piercing);
  void emit(EffectKind kind,int distance_mm,int lateral_mm,int end_mm=0);
  RunRules rules_;
  TubeGripTuning tube_;
  State state_;
};

// Current alignment only, for HUD guidance; actual impacts use projectile flight.
int aim_target(const Track& track,const State& state,int feature_offset);
enum class ContactKind { none, feature, traffic, hostile };
struct AimContact { ContactKind kind{ContactKind::none}; int index{-1},distance_mm{}; };
AimContact aim_contact(const Route& route,const State& state);

[[nodiscard]] Grade finish_grade(const State& state);

// Stable field-wise FNV-1a fingerprint; no padding or floating point.
std::uint64_t fingerprint(const State& state);
State replay(const Track& track, std::span<const Input> inputs, RunRules rules = {}, TubeGripTuning tube = {});
State replay(const Course& course, std::span<const Input> inputs, RunRules rules = {}, TubeGripTuning tube = {});
struct RenderPosition { int route_id{}; double distance_mm{}, lateral_mm{}, alpha{1.0}; };
RenderPosition interpolate(const Course& course, const State& previous,
                           const State& current, double alpha);
}
