#pragma once
#include "null_velocity/simulation.hpp"
#include <memory>

struct SDL_Window;
struct SDL_Gamepad;
struct SDL_AudioStream;

namespace presentation {
class NativeDisplay;
// SDL signed axis -> deterministic semantic input. No SDL dependency in this helper.
constexpr int steering_axis(int raw) {
  constexpr int dead = 8000;
  const int bounded = raw < -32768 ? -32768 : (raw > 32767 ? 32767 : raw);
  if (bounded > dead) {
    return (bounded-dead)*simulation::steering_max/(32767-dead);
  }
  if (bounded < -dead) {
    return (bounded+dead)*simulation::steering_max/(32768-dead);
  }
  return 0;
}

struct Controls {
  simulation::Input race;
  bool quit{}, restart{};
};

class Display {
public:
  Display();
  ~Display();
  Display(const Display&) = delete;
  Display& operator=(const Display&) = delete;

  Controls poll();
  void draw(const simulation::Course& course, const simulation::State& state,
            simulation::RenderPosition position);
private:
  void connect_gamepad();
  void update_audio(const simulation::State& state);
  SDL_AudioStream* audio_{};
  bool muted_{};
  double engine_phase_{}, cue_phase_{};
  int cue_samples_{}, cue_duration_{};
  double cue_frequency_{}, cue_slide_{};
  int audio_shots_{}, audio_damage_{}, audio_boosts_{}, audio_gates_{}, audio_count_{}, audio_seconds_{};
  simulation::Phase audio_phase_{simulation::Phase::racing};
  SDL_Gamepad* gamepad_{};
  bool restart_held_{};
  bool fullscreen_{};
  std::uint64_t feedback_tick_{};
  int feedback_damage_{}, feedback_boosts_{};
  SDL_Window* window_{};
  std::unique_ptr<NativeDisplay> native_;
};
}
