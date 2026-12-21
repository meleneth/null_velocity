#include "null_velocity/presentation.hpp"
#include "null_velocity/simulation.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <iostream>
#include <string_view>
#include <thread>

int main(int argc, char** argv) {
  try {
    const auto track = simulation::make_course();
    simulation::Race race(track);
    if (argc == 2 && std::string_view(argv[1]) == "--headless") {
      while (race.state().phase != simulation::Phase::finished) { race.step({}); }
      std::cout << "ticks=" << race.state().tick << " hash="
                << simulation::fingerprint(race.state()) << '\n';
      return 0;
    }

    presentation::Display display;
    using clock = std::chrono::steady_clock;
    constexpr double step_seconds = 1.0 / simulation::tick_rate;
    auto last = clock::now();
    double accumulator = 0.0;
    auto previous = race.state();
    while (true) {
      const auto controls = display.poll();
      if (controls.quit) { break; }
      const auto now = clock::now();
      if (controls.restart) {
        race.reset();
        previous = race.state();
        accumulator = 0.0;
      } else {
        accumulator += std::min(0.25,std::chrono::duration<double>(now-last).count());
      }
      last = now;
      while (accumulator >= step_seconds) {
        previous = race.state();
        race.step(controls.race);
        accumulator -= step_seconds;
      }
      const double alpha = accumulator/step_seconds;
      const auto& current = race.state();
      display.draw(track,current,
        std::lerp(static_cast<double>(previous.distance_mm),static_cast<double>(current.distance_mm),alpha),
        static_cast<double>(previous.lateral_mm)+alpha*static_cast<double>(
          track.lateral_delta(previous.lateral_mm,current.lateral_mm,current.distance_mm)));
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
