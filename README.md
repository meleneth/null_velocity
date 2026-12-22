# Velocity Null

An original high-speed 3D arcade tunnel racer: aggressive forward momentum, banked curves, branching routes, surface traversal, weapon encounters, and split-second route decisions. The objective is to capture the exhilaration of futuristic arcade racing while creating our own courses, vehicles, rules, art, audio, and identity.

Repository and executable: `null_velocity`.

**Status:** native vertical slice — Glass Relay, an original banked causeway with enclosed traversal and two successive physical forks leading to four alternate finishes (6.15–7.09 km), analog gamepad steering, braking, plasma combat, moving traffic and hostile craft, shield/hull damage and arcade scoring.

## Fresh-clone build

All native source and generated build infrastructure are already checked in.
Install CMake 3.24+, a C++20 compiler, Git, Ruby (for track/asset DSLs), Vulkan
development packages, glslangValidator, LLVM and the SDL Linux build
prerequisites listed in the Dockerfile. No Feral, Cast or DAST gem is needed.

```sh
cmake -S . -B build/native -DCMAKE_BUILD_TYPE=Debug
cmake --build build/native
ctest --test-dir build/native --output-on-failure
./build/native/null_velocity
```

Alternatively build and test inside the checked-in Debian Docker environment:
```sh
docker build -t null-velocity .
docker run --rm null-velocity
```

### Optional Feral lifecycle

```sh
feral build --configuration debug
feral test --configuration debug
feral run --configuration debug
```

The historical `bootstrap.sh` is for generating the original foundation
from an empty initial checkout, not building this game. It is a no-op in a
developed checkout. Android is not ported; Windows cross-compilation requires
platform validation of the game's Vulkan, Manyfold and renderer dependencies.
The native CMake build remains authoritative.

## Running the prototype

After building, run `feral run` (or launch the `null_velocity` executable directly). The game starts in desktop fullscreen; F11 toggles windowed/fullscreen mode. Use A/D or the left/right arrows to steer, Space/S/down to brake, J or left Ctrl to fire, R to restart, and Escape to quit. SDL3 gamepads support hot-plugging: left stick or D-pad to steer, left trigger or east face button (B/Circle) to brake, right trigger or south face button (A/Cross) to fire, Start to restart, and Back/Select to quit. Stick input uses a dead zone and signed integer commands from -1000 to +1000; keyboard uses full-scale commands. The first connected controller is active. Forward acceleration is automatic. The default race is timed arcade mode. A three-second countdown precedes the start; the clock begins at 18 seconds. Traverse full-width green checkpoint gates to extend time, capped at 30 seconds. Expiry and wrecking end the run; finishing produces a C–S grade from remaining time, score per kilometer, and cumulative shield/hull damage. R or Start immediately retries. Press M to toggle audio. Engine pitch follows speed and synthesized cues signal countdown, fire, boosts, checkpoints, damage, low time, and the finish; supported gamepads rumble for impacts and boosts. Audio initialization failure does not prevent play.

- `--practice`: untimed Glass Relay, no countdown.
- `--handling`: untimed 1.14 km handling lab, authored in `content/handling.rb`.
- `--headless`: run the default timed challenge without input, reporting tick count, state fingerprint, score, checkpoints, time remaining, and terminal phase.

Checkpoint gates are authored per route, independently of stationary and moving encounters: `checkpoint at: 900_000, seconds: 10`. Gates must be strictly ordered and inside the route; an extension is 1–30 seconds. Crossing a checkpoint or the finish on the final available tick is valid. Route selection never resets the clock. Both countdown and timer use authoritative simulation ticks, and terminal states freeze until reset. The first balancing pass is deliberately generous; timings and grade thresholds need live playtesting. Steering authority and response are speed-dependent; chaining boosts preserves unused duration up to four seconds.

Edit `content/tracks.rb` to author the course in millimeters and degrees. The Ruby compiler emits a versioned constexpr header during the build; invalid dimensions, feature ordering, out-of-bounds features and curves tighter than the road width are rejected. The runtime integrates unit-speed yaw and pitch to construct a spatial centerline with continuous heading, grade, bank and cross-section at joins. The segment DSL accepts endpoint `pitch:` (degrees of grade), `sweep:` (degrees of cross-section arc, from 0 flat to 360 enclosed), and `width:` (millimeters or a named width preset). Width defaults to **medium (24 m)** for a route; **small (16 m)** and **big (48 m)** are also available. Segment widths interpolate from the preceding endpoint; omitted width carries forward. Glass Relay begins at medium, widens through the approach, and enters its fork at big width, so both child roads start at medium width. The Cinder route contracts to small while Relay Express widens to big. `turn:` remains relative yaw in degrees. The previous segment endpoint supplies the next segment's initial pitch, bank and sweep; omitted pitch and sweep default to zero. Surface coordinates are distance along the cross-section in millimeters. The closed section of Glass Relay spans 530–1020 meters; lateral motion wraps across its seam instead of hitting an invisible edge. The road, obstacles and banked chase camera all sample the canonical surface.

The shared Glass Relay approach runs 3.64 km. At the first fork, steer left for **Cinder Cut** (1.66 km technical leg) or right for **Relay Express** (2.20 km high-speed leg). Cinder branches again into Furnace Drop (6.15 km total) and Copper Spine (6.35 km total); Express branches into Prism Vault (6.94 km total) and Skyline Rush (7.09 km total). The choice is based on the vehicle's actual lateral position at the junction, not a menu. A centerline tie goes right. At 650 meters to a fork, peripheral orange-left and cyan-right LED chevrons pulse outward without a central overlay. Each side displays a compact icon and a data-derived benefit from the next leg: a shorter distance, more boost pads, more repair pickups, or more targets and hostile vehicles. The current lane brightens on final approach. At 350 meters, matching animated directional LED tiles appear directly on the road. Guidance disappears after the fork. The HUD reports the active route, total traveled distance and distance to the next fork or finish.

The track DSL declares a rooted split tree: the first `track` is the entry, and `fork left: :cinder_cut, right: :relay_express` references two later named route declarations. The compiler emits versioned `RouteSpec` arrays, validates references, reachability, partitioned widths and initial divergence, and rejects multiple parents or cycles. The runtime anchors child geometry directly to the two halves of its parent's exit cross-section. Longitudinal tick overflow and cumulative distance are preserved across the handoff; the replay fingerprint includes the route ID and total traveled distance. Gameplay uses integer millimeters per 120 Hz tick and the renderer interpolates snapshots independently. The renderer uses tessellated SDL geometry with explicit perspective projection, near-plane clipping and a single ordered geometry batch, not a GPU depth-buffered 3D pipeline. Visual themes `:relay`, `:furnace`, `:copper`, `:prism`, and `:sky` are authored per route. Animated targets, pulsing boost chevrons, rotating repair rings, glowing tunnel ribs, exhaust plumes, hover/banking animation, visible enemy beams, impact rings, sparks, muzzle flash, and boost speed streaks derive from simulation ticks or deterministic effect snapshots. Effects do not affect physics. The camera rolls with the vehicle's surface normal in the conduit.

Current scope: directed split trees with lane-based route selection, no convergent merges or cycles, moving authored traffic/hostiles with deterministic lane motion and telegraphed enemy fire, no persistent replay file, and a single authoritative vehicle state. The current fork contract requires flat, open parent exits, two children each half the parent's exit width, and initial turns away from the seam. Arbitrary spatial intersections are not yet validated. EnTT/SML/eventpp remain available for the next milestone when multi-entity encounters and lifecycle transitions warrant them. The semantic-input replay API is headless and independent of SDL.

## Arcade combat and scoring

Hold fire to launch the surface-guided plasma cannon at 10 shots per second. Each discrete bolt travels at 3,200 mm/tick (384 m/s) up to 80 m ahead from the player, retains its launch lane, and resolves the earliest swept collision with a live barrier, target, moving hostile or invulnerable traffic. Targets are magenta diamonds; barriers are orange. A successful hit removes the encounter and awards its authored points, with a combo multiplier of up to five for hits within a four-second window. Boosts award their authored points, impacts deduct 100 (minimum score zero) and reset the combo, and finishing awards 500. Misses do not immediately reset the combo. Projectile slots, cooldown, score, destroyed-feature flags, combo timing and effect events are deterministic replay state. The HUD shows current alignment, not a guaranteed future hit. Bolts expire at the route boundary; they do not choose a fork.

Author encounters in track coordinates using e.g. `target at: 65_000, lateral: 0, half_width: 800, points: 250`. Barriers and boosts also accept points. A course supports at most 1024 authored feature instances with stable IDs across routes. The weapon uses deterministic surface-guided projectile flight and swept impacts, including moving hostile craft. The bounded authored vehicles use explicit stable indexed component state; a more general ECS-driven encounter simulation remains future work.

## Moving encounters and damage

Traffic and hostile vehicles are authored independently of stationary features. Speed is millimeters per simulation tick, while the weave amplitude is millimeters around the authored lane. For example:

~~~ruby
traffic at: 150_000, lateral: 0, speed: 350, weave: 2_000
hostile at: 430_000, lateral: 4_000, speed: 300, weave: 1_500
repair at: 350_000, lateral: 0
~~~

Amber cargo traffic is invulnerable and blocks plasma bolts. Red hostile craft can be destroyed for points and periodically telegraph a lane-targeted attack: change lanes before the attack resolves or destroy the hostile during the warning. Traffic collisions damage the player but the traffic remains active. Up to 128 authored moving vehicles have stable deterministic identities across the course.

The player has 100 shield and 100 hull. Contact deals some piercing hull damage even with shield available; hostile fire is absorbed by shield first. Hull damage progressively detaches six visual combat craft modules (paired wings, paired engine nacelles, nose fairing, paired stabilizer assembly). Debris is reconstructed from the impact frame and detachment tick. Repair pickups replenish 45 shield and 25 hull, capped at 100, but do not regenerate detached modules. Hull zero ends the run. Damage, surviving modules, moving vehicle positions and behavior are included in the deterministic state fingerprint. Detachable parts and debris are currently presentation effects, not separately collidable rigid bodies.

## Engineering direction

- Native C++20 simulation, EnTT ECS, Boost.Ext SML state machines and eventpp; composition over inheritance.
- SDL3 presentation and input, separate from simulation and content compilation. Start with native 3D track rendering; evaluate the renderer with a playable slice before committing to a graphics architecture.
- Trusted Ruby authoring DSLs compile to validated, versioned, data-only artifacts. Native runtime owns gameplay; no arbitrary Ruby evaluation at runtime.
- Fixed-step simulation, stable iteration and event order, explicit seeded RNG, recorded semantic inputs, reproducible replay and state hashes within a declared build/platform compatibility scope.
- Separate authoritative simulation from interpolated rendering, audio, effects and tooling. Only the executable composition root wires the domains together.
- Catch2, CTest, strict diagnostics, sanitizer and coverage profiles, formatting, linting, and optional Tracy profiling.
- Feral, Cast and Manyfold handle generation and assets where appropriate; native build manifests remain authoritative.

## Content model

Start by defining the authoring vocabulary independently of the runtime representation:

| DSL domain | Responsibility |
| --- | --- |
| Track | Directed route graph, centerline geometry, cross-sections, curves, banking, junctions, surface continuity |
| Surface | Grip, boost, damage, traction and traversal rules |
| Vehicle | Acceleration, braking, steering, speed limits, handling, equipment |
| Encounter | Obstacles, opponents, triggers, spawn and cleanup policies |
| Campaign | Route selection, checkpoints, progression and scoring rules |
| Presentation | Materials, scenery, lighting, effects and audio cues |

Tracks are spatial graphs with distance along a segment as a stable coordinate. Cross-section and orientation are derived from one canonical track frame; rendering, collision, traversal and authoring inspection must agree. A track compiler should reject disconnected references, invalid dimensions, degenerate curves, discontinuous joins outside defined tolerances and unsupported traversal transitions. Compiler diagnostics identify the original authored declaration.

A bespoke design tool is planned for assembling courses, inspecting joins, previewing curvature and banking, checking route connectivity, and running deterministic traversal fixtures. The DSL remains the source of truth, not the editor.

## First milestone

1. **Implemented:** generate and validate a minimal straight/curved track manifest.
2. **Implemented:** traverse an original track at fixed simulation ticks, with lateral steering and a chase camera.
3. **Implemented:** generate course geometry from the same frames used by simulation; demonstrate banking, hills, half-pipes and enclosed traversal.
4. **Implemented:** boost zones, barriers, lane-based branching decisions and deterministic replay tests.
5. Initial speed-dependent handling, boost chaining, timed arcade loop, synthesized audio, controller rumble and handling lab implemented. Next: tune from live playtesting before expanding vehicle variety, encounter architecture, progression or a track editor.

## Development policy

Keep the first playable slice small. Validate the underlying geometry and gameplay contracts before expanding content. All automated CI is GitLab-only; do not add or trigger GitHub Actions. Build, test, and inspect locally before publishing implementation changes.

## Development

CMake 3.24+, C++20 compiler, Git.

Run from the project root:

~~~sh
feral configure
feral build
feral test
feral run
~~~

Feral actions require a clean Git working tree. Generators commit each logical change; status and explain are read-only exceptions.

## Installed capabilities

<!-- feral:capabilities:start -->
<!-- feral:entry:6c6962726172793a73696d756c6174696f6e -->
- Static library `simulation`; implementation in `src/simulation/`. Link with `feral link TARGET simulation`.
<!-- feral:entry:6c6962726172793a70726573656e746174696f6e -->
- Static library `presentation`; implementation in `src/presentation/`. Link with `feral link TARGET presentation`.
<!-- feral:entry:7573653a656e74743a73696d756c6174696f6e -->
- Recipe `entt` (`v3.15.0`) links `EnTT::EnTT` to `simulation`.
<!-- feral:entry:7573653a736d6c3a73696d756c6174696f6e -->
- Recipe `sml` (`v1.1.8`) links `Boost::sml` to `simulation`.
<!-- feral:entry:7573653a6576656e7470703a73696d756c6174696f6e -->
- Recipe `eventpp` (`v0.1.3`) links `eventpp::eventpp` to `simulation`.
<!-- feral:entry:7573653a6a736f6e3a73696d756c6174696f6e -->
- Recipe `json` (`v3.11.3`) links `nlohmann_json::nlohmann_json` to `simulation`.
<!-- feral:entry:7573653a666d743a6e756c6c5f76656c6f63697479 -->
- Recipe `fmt` (`12.1.0`) links `fmt::fmt` to `null_velocity`.
<!-- feral:entry:7573653a73646c333a70726573656e746174696f6e -->
- Recipe `sdl3` (`release-3.4.0`) links `SDL3::SDL3` to `presentation`.
<!-- feral:entry:7573653a73646c5f7474663a70726573656e746174696f6e -->
- Recipe `sdl_ttf` (`release-3.2.2`) links `SDL3_ttf::SDL3_ttf` to `presentation`.
<!-- feral:entry:636174636832 -->
- Catch2 v3.5.2; run `feral test` or CTest. Tests live in `tests/`.
<!-- feral:entry:6c696e6b3a6e756c6c5f76656c6f636974793a73696d756c6174696f6e -->
- `null_velocity` privately links `simulation`.
<!-- feral:entry:6c696e6b3a6e756c6c5f76656c6f636974793a70726573656e746174696f6e -->
- `null_velocity` privately links `presentation`.
<!-- feral:entry:636f646567656e3a747261636b733a73696d756c6174696f6e -->
- Edit `content/tracks.rb`; `tools/generate_tracks.rb` generates a build-directory header for `simulation`.
<!-- feral:entry:7573653a6d616e79666f6c64 -->
- Recipe `manyfold` (`c1ead808f74c7180ff69e959b85bfe284a98d231`) provides build-time functions.
<!-- feral:entry:6173736574733a7363656e6572793a70726573656e746174696f6e -->
- Manyfold cooks `assets/scenery/` and embeds the bundle in `presentation`. Native Linux/Android only.
<!-- feral:entry:74726163793a73696d756c6174696f6e -->
- Tracy v0.13.1 for `simulation`; include `feral/profile.hpp`, activate `desktop-tracy`, then run and attach the profiler.
<!-- feral:entry:74726163793a70726573656e746174696f6e -->
- Tracy v0.13.1 for `presentation`; include `feral/profile.hpp`, activate `desktop-tracy`, then run and attach the profiler.
<!-- feral:entry:7175616c697479 -->
- Strict compiler warnings, clang-tidy and isolated sanitizer profiles (`desktop-asan`, `desktop-ubsan`, `desktop-tsan`, `desktop-lint`).
<!-- feral:entry:6d6f64756c653a636f766572616765 -->
- Run `feral coverage` for native GCC/gcovr HTML and Cobertura reports in the desktop-coverage build.
<!-- feral:entry:6d6f64756c653a636c616e672d666f726d6174 -->
- Run `feral format` to rewrite first-party sources or `feral format-check` to verify them.
<!-- feral:entry:6d6f64756c653a636c616e672d74696479 -->
- Run `feral lint` for compilation-database-based first-party analysis.
<!-- feral:entry:646f636b6572 -->
- Build and test in Docker with `docker build -t project .`.
<!-- feral:entry:6769746c6162 -->
- GitLab CI runs debug, release, sanitizer and clang-tidy jobs. No GitHub Actions.
<!-- feral:entry:646562 -->
- Edit and commit `packaging/debian/metadata.cmake`, then run `feral package` (native Release). Packages appear in `build/desktop/release/packages/`. Requires CPack, dpkg and dpkg-dev.
<!-- feral:capabilities:end -->

## Native perspective rendering

The chase camera, sampled track surface, route forks, vehicle parts, traffic
and combat geometry now submit world-space indexed meshes through Parallax.
Parallax provides Vulkan depth testing, perspective clipping, HDR bloom,
material lighting and bounded streamed geometry. The road and vehicles share
persistent GPU buffers; tessellation remains CPU-side and uses the same
simulation geometry. The HUD is a separate post-tone-map Parallax Canvas layer.
SDL still owns the window, input, audio and gamepad. Simulation is unchanged.

Existing checkouts: enable the Vulkan capability once with the installed
Feral generator (`feral use vulkan --target presentation`) to record the SDK
and regenerate Docker/GitLab dependency policy. The checked-in bootstrap uses
that capability for new projects. Native builds require Vulkan 1.2 headers,
loader and glslangValidator; shaders compile offline from the pinned Parallax
source, and the Debian runtime package installs the SPIR-V files.
`feral build`, `feral test` and `feral run` then work with the desktop profile.

## Active racing line and tube grip

The craft no longer automatically tracks a fixed lateral coordinate in bends.
Curvature produces speed-squared outward slip, projected along the banked
surface (including climb/grade curvature), with slower cornering and banking
reducing that slip. Countersteering preserves speed; open-track edge scrapes
retain their existing speed penalty. All handling calculations are integer,
and the grip state participates in deterministic replay fingerprints.

Fully enclosed geometry still wraps for collision and rendering queries.
Driving around its entire circumference, however, requires adhesion:
- Straight tube engagement: 1100 mm/tick (475.2 km/h); normal maximum is
  1050 and boost maximum is 1500.
- An outside wall reduces the threshold (up to 250 mm/tick); the inside
  wall raises it (up to 500 mm/tick). A tight inner bend can reject even
  a fully boosted craft.
- Grip releases 40 mm/tick below the local threshold to avoid flicker.
  Braking and collisions can drop the craft out of grip; above the lower
  half it slides back down without snapping to the floor or wrapping.
- The HUD reports grip status in enclosed sectors.

Tune directly at launch, without a rebuild, for example:

```sh
./build/desktop/debug/null_velocity --handling --tube-grip-speed 1100 --tube-corner-bias 500
```

Additional options: `--tube-grip-hysteresis 40` and
`--tube-recovery-speed 160`. Values are mm per 120 Hz tick. See `--help`.
The defaults live in `simulation::TubeGripTuning`; custom deterministic
replays must use the same tuning as the original run.
