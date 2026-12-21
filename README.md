# Velocity Null

An original high-speed 3D arcade tunnel racer: aggressive forward momentum, banked curves, branching routes, surface traversal, weapon encounters, and split-second route decisions. The objective is to capture the exhilaration of futuristic arcade racing while creating our own courses, vehicles, rules, art, audio, and identity.

Repository and executable: `null_velocity`.

**Status:** design and bootstrap only. No playable implementation yet.

## Bootstrap

From a fresh clone, with Git configured and Feral installed or available from its source checkout:

```sh
git clone https://github.com/meleneth/null_velocity.git
cd null_velocity
FERAL_HOME=/absolute/path/to/feral bash bootstrap.sh
```

If `feral` is already an executable on PATH, omit `FERAL_HOME`. For source checkout setup, see [Feral](https://github.com/meleneth/feral).

The script creates the C++ foundation in an isolated temporary Git repository, installs the selected Feral capabilities, then merges the generated history into the clean project checkout. The existing README and script survive. No push or remote CI execution is requested. Repeat after a successful bootstrap is a no-op.

The generated project uses CMake and C++20 and does not require Feral at build time. Debian Trixie Docker tooling and GitLab CI are generated; there are no GitHub Actions. The first scaffold is not a playable game.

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

1. Generate and validate a minimal straight/curved track manifest.
2. Traverse an original track at fixed simulation ticks, with lateral steering and a chase camera.
3. Generate a visible course mesh from the same geometry used by simulation; demonstrate banking and a continuous surface.
4. Add one branching decision, boost zone and obstacle with deterministic replay tests.
5. Tune the feeling of speed and handling before expanding combat, vehicle variety, progression, or a track editor.

## Development policy

Keep the first playable slice small. Validate the underlying geometry and gameplay contracts before expanding content. All automated CI is GitLab-only; do not add or trigger GitHub Actions. Build, test, and inspect locally before publishing implementation changes.
