#include "null_velocity/simulation.hpp"
#include <catch2/catch_test_macros.hpp>
#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

using namespace simulation;

TEST_CASE("track frames remain continuous and orthonormal across joins") {
  const auto track = make_course();
  REQUIRE(track.length_mm() == 1590000);
  int distance = 0;
  for (const int length : {140000,220000,170000,280000,210000,200000,190000}) {
    distance += length;
    const auto a = track.sample(static_cast<double>(distance)-0.001);
    const auto b = track.sample(static_cast<double>(distance)+0.001);
    REQUIRE(dot(a.center-b.center,a.center-b.center) < 1e-10);
    REQUIRE(dot(a.right-b.right,a.right-b.right) < 1e-10);
    REQUIRE(dot(a.forward-b.forward,a.forward-b.forward) < 1e-10);
  }
  for (int d=0; d<=track.length_mm(); d+=10000) {
    const auto frame = track.sample(static_cast<double>(d));
    REQUIRE(std::abs(dot(frame.forward,frame.right)) < 1e-12);
    REQUIRE(std::abs(dot(frame.up,frame.right)) < 1e-12);
    REQUIRE(std::abs(dot(frame.up,frame.up)-1.0) < 1e-12);
    REQUIRE(std::abs(dot(frame.right,frame.right)-1.0) < 1e-12);
  }
}

TEST_CASE("invalid route geometry and feature declarations are rejected") {
  const std::array bad{SegmentSpec{10000,120,0}};
  REQUIRE_THROWS_AS((Track{16000,bad,{}}),std::invalid_argument);
  const std::array good{SegmentSpec{100000,0,0}};
  const std::array misplaced{Feature{FeatureKind::boost,20000,7900,500}};
  REQUIRE_THROWS_AS((Track{16000,good,misplaced}),std::invalid_argument);
}

TEST_CASE("same semantic input recording produces identical race state") {
  const auto track = make_course();
  std::vector<Input> inputs(3000);
  for (std::size_t i=0;i<inputs.size();++i) {
    inputs[i] = {i%240 < 60 ? -1 : (i%240 < 120 ? 1 : 0),i%400 < 20};
  }
  const auto a = replay(track,inputs);
  const auto b = replay(track,inputs);
  REQUIRE(a == b);
  REQUIRE(fingerprint(a) == fingerprint(b));
  REQUIRE(fingerprint(a) != fingerprint(State{}));
}

TEST_CASE("boost, collision, finish and restart are authoritative") {
  const std::array segments{SegmentSpec{100000,0,0}};
  const std::array features{Feature{FeatureKind::boost,10000,0,1000},
                            Feature{FeatureKind::barrier,40000,0,1000}};
  const Track track(16000,segments,features);
  Race race(track);
  for (int i=0;i<1000 && race.state().boosts==0;++i) { race.step({}); }
  REQUIRE(race.state().boosts == 1);
  REQUIRE(race.state().boost_ticks == 240);
  for (int i=0;i<1000 && race.state().impacts==0;++i) { race.step({}); }
  REQUIRE(race.state().impacts == 1);
  REQUIRE(race.state().boost_ticks == 0);
  REQUIRE(race.state().speed_mm_per_tick < 600);
  for (int i=0;i<2000;++i) { race.step({}); }
  REQUIRE(race.state().phase == Phase::finished);
  REQUIRE(race.state().distance_mm == track.length_mm());
  const auto finished = race.state();
  race.step({1,true});
  REQUIRE(race.state() == finished);
  race.reset();
  REQUIRE(race.state() == State{});
}

TEST_CASE("steering avoids barriers and respects track boundary") {
  const std::array segments{SegmentSpec{100000,0,0}};
  const std::array features{Feature{FeatureKind::barrier,40000,0,1000}};
  const Track track(16000,segments,features);
  Race race(track);
  for (int i=0;i<100;++i) { race.step({1,false}); }
  REQUIRE(race.state().lateral_mm == 7550);
  for (int i=0;i<2000;++i) { race.step({0,false}); }
  REQUIRE(race.state().phase == Phase::finished);
  REQUIRE(race.state().impacts == 0);
}
