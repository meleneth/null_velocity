#pragma once
#include "null_velocity/simulation.hpp"

struct SDL_Window;
struct SDL_Renderer;

namespace presentation {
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
  void draw(const simulation::Track& track, const simulation::State& state,
            double distance_mm, double lateral_mm);
private:
  SDL_Window* window_{};
  SDL_Renderer* renderer_{};
};
}
