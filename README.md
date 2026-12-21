# null_velocity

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
