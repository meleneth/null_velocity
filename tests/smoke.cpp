#include "null_velocity/simulation.hpp"
#include "null_velocity/presentation.hpp"
#include <catch2/catch_test_macros.hpp>
#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

using namespace simulation;

TEST_CASE("track frames remain continuous and orthonormal across joins") {
  const auto course = make_course();
  const auto& track = course.route(0).track;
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
  const auto course = make_course();
  std::vector<Input> inputs(5000);
  for (std::size_t i=0;i<inputs.size();++i) {
    inputs[i] = {i%240 < 60 ? -steering_max : (i%240 < 120 ? steering_max : 0),i%400 < 20};
  }
  const auto a = replay(course,inputs);
  const auto b = replay(course,inputs);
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
  const auto course = make_course();
  const auto& track = course.route(0).track;
  REQUIRE_FALSE(track.enclosed(529999));
  REQUIRE(track.enclosed(530000));
  REQUIRE(track.enclosed(810000));
  REQUIRE(track.enclosed(1020000));
  REQUIRE_FALSE(track.enclosed(1020001));
  const auto frame = track.sample(600000.0);
  const auto delta = frame.surface(-12.0)-frame.surface(12.0);
  REQUIRE(dot(delta,delta)<1e-20);
  const auto up_delta = frame.surface_up(-12.0)-frame.surface_up(12.0);
  REQUIRE(dot(up_delta,up_delta)<1e-20);
  REQUIRE(dot(frame.surface_up(0),frame.surface_up(12.0)) < -0.999999);
  REQUIRE(track.lateral_delta(11900,-11900,600000)==200);
  REQUIRE(track.lateral_delta(11900,-11900,200000)==-23800);
  REQUIRE(std::abs(track.sample(300000.0).center.y)>1.0);
}

TEST_CASE("continuous steering wraps around the closed conduit") {
  const std::array segments{SegmentSpec{10000,0,0,0,360},
                            SegmentSpec{100000,0,0,0,360},
                            SegmentSpec{30000,0,0,0,0}};
  const Track track(16000,segments,{});
  Race race(track);
  bool wrapped = false;
  for(int i=0;i<1500 && race.state().phase==Phase::racing;++i) {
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

TEST_CASE("fork child entrances exactly partition the parent exit") {
  const auto course=make_course();
  const auto& parent=course.route(0);
  const auto& left=course.route(parent.left);
  const auto& right=course.route(parent.right);
  REQUIRE(parent.fork());
  REQUIRE(left.parent==0);
  REQUIRE(right.parent==0);
  REQUIRE(left.start_mm==parent.track.length_mm());
  REQUIRE(right.start_mm==parent.track.length_mm());
  const auto exit=parent.track.sample(static_cast<double>(parent.track.length_mm()));
  const auto left_entrance=left.track.sample(0.0);
  const auto right_entrance=right.track.sample(0.0);
  const auto left_delta=exit.surface(-24.0)-left_entrance.surface(-12.0);
  const auto right_delta=exit.surface(24.0)-right_entrance.surface(12.0);
  const auto seam=left_entrance.surface(12.0)-right_entrance.surface(-12.0);
  REQUIRE(dot(left_delta,left_delta)<1e-20);
  REQUIRE(dot(right_delta,right_delta)<1e-20);
  REQUIRE(dot(seam,seam)<1e-20);
}

TEST_CASE("physical lane choice selects a distinct route and preserves cumulative progress") {
  const auto course=make_course();
  for(const int direction : {-1,1}) {
    Race race(course);
    State before{}, after{};
    for(int i=0;i<10000 && race.state().phase==Phase::racing;++i) {
      const auto previous=race.state();
      const int steering=previous.route_id==0 && previous.distance_mm>1470000 ?
                         direction*steering_max : 0;
      race.step({steering,false});
      if(previous.route_id!=race.state().route_id) {
        before=previous;
        after=race.state();
        REQUIRE(after.route_id==(direction<0 ? 1 : 2));
        REQUIRE(after.total_distance_mm>before.total_distance_mm);
        REQUIRE(after.total_distance_mm==course.route(after.route_id).start_mm+after.distance_mm);
      }
    }
    REQUIRE(race.state().phase==Phase::finished);
    REQUIRE(race.state().route_id==(direction<0 ? 1 : 2));
    REQUIRE(race.state().total_distance_mm==(direction<0 ? 2010000 : 2240000));
    const auto start=interpolate(course,before,after,0.0);
    const auto end=interpolate(course,before,after,1.0);
    REQUIRE(start.route_id==before.route_id);
    REQUIRE(end.route_id==after.route_id);
    REQUIRE(end.distance_mm==static_cast<double>(after.distance_mm));
    REQUIRE(end.lateral_mm==static_cast<double>(after.lateral_mm));
  }
}

TEST_CASE("invalid fork references and nonpartitioning child widths are rejected") {
  const std::array root{SegmentSpec{100000,0,0}};
  const std::array left{SegmentSpec{100000,-30,0}};
  const std::array right{SegmentSpec{100000,30,0}};
  const std::array bad{
    RouteSpec{"root",16000,root,{},1,2},
    RouteSpec{"left",10000,left,{}},
    RouteSpec{"right",8000,right,{}}
  };
  REQUIRE_THROWS_AS(Course(bad),std::invalid_argument);
  const std::array cycle{RouteSpec{"root",16000,root,{},0,1},
                         RouteSpec{"right",8000,right,{}}};
  REQUIRE_THROWS_AS(Course(cycle),std::invalid_argument);
}

TEST_CASE("pulse selects nearest aligned target and destroys it once") {
  const std::array segments{SegmentSpec{100000,0,0}};
  const std::array features{
    Feature{FeatureKind::target,10000,3000,500,250},
    Feature{FeatureKind::barrier,20000,0,500,100},
    Feature{FeatureKind::target,30000,0,500,250}};
  const Track track(16000,segments,features);
  Race race(track);
  REQUIRE(pulse_target(track,race.state(),0)==1);
  race.step({0,false,true});
  REQUIRE(race.state().feature_destroyed(1));
  REQUIRE_FALSE(race.state().feature_destroyed(0));
  REQUIRE(race.state().score==100);
  REQUIRE(race.state().hits==1);
  for(int i=0;i<pulse_cooldown_ticks;++i) { race.step({0,false,true}); }
  REQUIRE(race.state().feature_destroyed(2));
  REQUIRE(race.state().score==600);
  REQUIRE(race.state().combo==2);
  REQUIRE(race.state().hits==2);
  REQUIRE(race.state().shots==2);
  for(int i=0;i<1000;++i) { race.step({}); }
  REQUIRE(race.state().impacts==0);
  REQUIRE(race.state().score==1100);
  race.reset();
  REQUIRE(race.state()==State{});
}
TEST_CASE("firing is deterministic across route feature offsets") {
  const auto course=make_course();
  std::vector<Input> inputs(5000,{0,false,true});
  const auto a=replay(course,inputs);
  const auto b=replay(course,inputs);
  REQUIRE(a==b);
  REQUIRE(fingerprint(a)==fingerprint(b));
  REQUIRE(a.phase==Phase::finished);
  REQUIRE(a.shots>0);
  REQUIRE(a.hits>0);
  REQUIRE(a.score>500);
  REQUIRE(course.route(1).feature_offset>0);
  REQUIRE(course.route(2).feature_offset>course.route(1).feature_offset);
}

TEST_CASE("variable width interpolates and fork children inherit the exit width") {
  const auto course=make_course();
  const auto& track=course.route(0).track;
  REQUIRE(track.half_width_mm(0)==12000);
  REQUIRE(track.half_width_mm(360000)==24000);
  REQUIRE(track.half_width_mm(530000)==12000);
  REQUIRE(track.half_width_mm(track.length_mm())==24000);
  REQUIRE(course.route(1).track.half_width_mm(0)==12000);
  REQUIRE(course.route(1).track.half_width_mm(220000)==8000);
  REQUIRE(std::abs(track.sample(250000.0).width_m-36.0)<1e-10);
}
TEST_CASE("invulnerable traffic blocks pulses and contact damages the hull") {
  const std::array segments{SegmentSpec{100000,0,0}};
  const std::array vehicles{VehicleSpec{VehicleKind::traffic,10000,0,1000,100,0,0}};
  const std::array routes{RouteSpec{"root",24000,segments,{},-1,-1,vehicles}};
  const Course course(routes);
  Race race(course);
  race.step({0,false,true});
  REQUIRE(race.state().shots==1);
  REQUIRE(race.state().hits==0);
  REQUIRE(race.state().vehicles[0].phase==VehiclePhase::active);
  for (int i=0;i<1000 && race.state().traffic_impacts==0;++i) { race.step({0,false,true}); }
  REQUIRE(race.state().traffic_impacts==1);
  REQUIRE(race.state().hull<100);
  REQUIRE(race.state().shield<100);
  REQUIRE(race.state().vehicles[0].phase==VehiclePhase::active);
  REQUIRE(race.state().destroyed==0);
}
TEST_CASE("impacts detach structural modules and repair does not regrow them") {
  const std::array segments{SegmentSpec{100000,0,0}};
  const std::array features{Feature{FeatureKind::barrier,10000,0,1000},
                            Feature{FeatureKind::barrier,20000,0,1000},
                            Feature{FeatureKind::repair,30000,0,1000,50}};
  const Track track(24000,segments,features);
  Race race(track);
  for (int i=0;i<3000 && race.state().repairs==0;++i) { race.step({}); }
  REQUIRE(race.state().repairs==1);
  REQUIRE(race.state().hull==100);
  REQUIRE(race.state().parts!=all_parts);
  REQUIRE(race.state().debris[0].tick>0);
  REQUIRE(race.state().feature_destroyed(2));
}
