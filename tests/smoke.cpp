#include "null_velocity/simulation.hpp"
#include "null_velocity/presentation.hpp"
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
    const auto surface_delta = a.surface(6.0)-b.surface(6.0);
    REQUIRE(dot(surface_delta,surface_delta)<1e-10);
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
    inputs[i] = {i%240 < 60 ? -steering_max : (i%240 < 120 ? steering_max : 0),i%400 < 20};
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
  race.step({steering_max,true});
  REQUIRE(race.state() == finished);
  race.reset();
  REQUIRE(race.state() == State{});
}

TEST_CASE("steering avoids barriers and respects track boundary") {
  const std::array segments{SegmentSpec{100000,0,0}};
  const std::array features{Feature{FeatureKind::barrier,40000,0,1000}};
  const Track track(16000,segments,features);
  Race race(track);
  for (int i=0;i<100;++i) { race.step({steering_max,false}); }
  REQUIRE(race.state().lateral_mm == 7550);
  for (int i=0;i<2000;++i) { race.step({0,false}); }
  REQUIRE(race.state().phase == Phase::finished);
  REQUIRE(race.state().impacts == 0);
}

TEST_CASE("signed stick input has a symmetric dead zone and full endpoints") {
  using presentation::steering_axis;
  REQUIRE(steering_axis(0)==0);
  REQUIRE(steering_axis(8000)==0);
  REQUIRE(steering_axis(-8000)==0);
  REQUIRE(steering_axis(32767)==steering_max);
  REQUIRE(steering_axis(-32768)==-steering_max);
  REQUIRE(steering_axis(20000)>0);
  REQUIRE(steering_axis(20000)<steering_max);
  REQUIRE(steering_axis(-20000)==-steering_axis(20000));
  const std::array segments{SegmentSpec{100000,0,0}};
  const Track track(16000,segments,{});
  Race half(track), full(track);
  for(int i=0;i<30;++i) {
    half.step({steering_max/2,false});
    full.step({steering_max,false});
  }
  REQUIRE(half.state().lateral_mm>0);
  REQUIRE(half.state().lateral_mm<full.state().lateral_mm);
}

TEST_CASE("enclosed sections close exactly and expose continuous surface frames") {
  const auto track = make_course();
  REQUIRE_FALSE(track.enclosed(529999));
  REQUIRE(track.enclosed(530000));
  REQUIRE(track.enclosed(810000));
  REQUIRE(track.enclosed(1020000));
  REQUIRE_FALSE(track.enclosed(1020001));
  const auto frame = track.sample(600000.0);
  const auto delta = frame.surface(-8.0)-frame.surface(8.0);
  REQUIRE(dot(delta,delta)<1e-20);
  const auto up_delta = frame.surface_up(-8.0)-frame.surface_up(8.0);
  REQUIRE(dot(up_delta,up_delta)<1e-20);
  REQUIRE(dot(frame.surface_up(0),frame.surface_up(8.0)) < -0.999999);
  REQUIRE(track.lateral_delta(7900,-7900,600000)==200);
  REQUIRE(track.lateral_delta(7900,-7900,200000)==-15800);
  REQUIRE(std::abs(track.sample(300000.0).center.y)>1.0);
}

TEST_CASE("continuous steering wraps around the closed conduit") {
  const std::array segments{SegmentSpec{10000,0,0,0,360},
                            SegmentSpec{100000,0,0,0,360},
                            SegmentSpec{30000,0,0,0,0}};
  const Track track(16000,segments,{});
  Race race(track);
  bool wrapped = false;
  for(int i=0;i<1500 && race.state().phase!=Phase::finished;++i) {
    const auto previous = race.state();
    race.step({steering_max,false});
    const auto& current = race.state();
    if(previous.lateral_mm>7000 && current.lateral_mm<-7000) {
      REQUIRE(track.enclosed(current.distance_mm));
      REQUIRE(track.lateral_delta(previous.lateral_mm,current.lateral_mm,current.distance_mm)==145);
      REQUIRE(current.lateral_velocity==145);
      wrapped = true;
    }
  }
  REQUIRE(wrapped);
  REQUIRE(race.state().phase==Phase::finished);
  REQUIRE(std::abs(race.state().lateral_mm)<=7550);
}
