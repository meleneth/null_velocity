#include "null_velocity/presentation.hpp"
#include "null_velocity/simulation.hpp"

#include <algorithm>
#include <chrono>
#include <charconv>
#include <cmath>
#include <exception>
#include <iostream>
#include <string_view>
#include <stdexcept>
#include <string>
#include <thread>

int main(int argc, char** argv) {
  try {
    bool handling=false,practice=false,headless=false;
    simulation::TubeGripTuning tube;
    for(int i=1;i<argc;++i) {
      const std::string_view arg(argv[i]);
      const auto value=[&]() {
        if(i+1>=argc) { throw std::invalid_argument("missing value for "+std::string(arg)); }
        const std::string_view raw(argv[++i]);
        int parsed{};
        const auto result=std::from_chars(raw.data(),raw.data()+raw.size(),parsed);
        if(result.ec!=std::errc{} || result.ptr!=raw.data()+raw.size()) {
          throw std::invalid_argument("invalid integer for "+std::string(arg));
        }
        return parsed;
      };
      if(arg=="--handling") { handling=true; }
      else if(arg=="--practice") { practice=true; }
      else if(arg=="--headless") { headless=true; }
      else if(arg=="--tube-grip-speed") { tube.engage_speed=value(); }
      else if(arg=="--tube-corner-bias") { tube.corner_bias=value(); }
      else if(arg=="--tube-grip-hysteresis") { tube.hysteresis=value(); }
      else if(arg=="--tube-recovery-speed") { tube.recovery_velocity=value(); }
      else if(arg=="--help") {
        std::cout<<"Usage: null_velocity [--handling|--practice] [--headless]\n"
          "  --tube-grip-speed N       straight tube engage speed (1100)\n"
          "  --tube-corner-bias N       maximum inside grip penalty (500)\n"
          "  --tube-grip-hysteresis N   speed below threshold before release (40)\n"
          "  --tube-recovery-speed N    downhill slip speed (160)\n"
          "  All speeds are mm per 120 Hz tick.\n";
        return 0;
      } else { throw std::invalid_argument("unknown argument "+std::string(arg)); }
    }
    const auto course=handling ? simulation::make_handling_course() : simulation::make_course();
    simulation::Race race(course,(handling || practice) ? simulation::RunRules{} : simulation::arcade_rules,tube);
    if (headless) {
      while (race.state().phase == simulation::Phase::countdown ||
             race.state().phase == simulation::Phase::racing) { race.step({}); }
      std::cout << "ticks=" << race.state().tick << " hash="
                << simulation::fingerprint(race.state()) << " route="
                << course.route(race.state().route_id).name << " score="
                << race.state().score << " checkpoints=" << race.state().checkpoints
                << " remaining_ticks=" << race.state().remaining_ticks << " phase="
                << static_cast<int>(race.state().phase) << '\n';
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
      display.draw(course,current,simulation::interpolate(course,previous,current,alpha));
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
