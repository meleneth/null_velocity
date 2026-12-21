#pragma once
#include "null_velocity/simulation.hpp"

struct SDL_Window;
struct SDL_Renderer;
struct SDL_Gamepad;

namespace presentation {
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
  SDL_Gamepad* gamepad_{};
  bool restart_held_{};
  bool fullscreen_{};
  SDL_Window* window_{};
  SDL_Renderer* renderer_{};
};
}
