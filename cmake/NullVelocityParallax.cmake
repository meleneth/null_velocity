# Game-specific consumer wiring; Feral owns platform packages and SDK policy.
find_package(Vulkan 1.2 REQUIRED COMPONENTS glslangValidator)
FetchContent_Declare(null_velocity_parallax
  GIT_REPOSITORY "https://github.com/meleneth/parallax.git"
  GIT_TAG "c62a2cff668c25be0a7a27e5a915f297801502e5")
FetchContent_MakeAvailable(null_velocity_parallax)
target_sources(presentation PRIVATE
  "${CMAKE_CURRENT_LIST_DIR}/../src/presentation/native_display.cpp"
  "${CMAKE_CURRENT_LIST_DIR}/../src/presentation/world_mesh.cpp")
target_link_libraries(presentation PRIVATE parallax::renderer)
target_sources(null_velocity_smoke PRIVATE
  "${CMAKE_CURRENT_LIST_DIR}/../src/presentation/world_mesh.cpp"
  "${CMAKE_CURRENT_LIST_DIR}/../tests/world_mesh_tests.cpp")
target_link_libraries(null_velocity_smoke PRIVATE parallax::renderer)
set(null_velocity_shader_dir "${CMAKE_CURRENT_BINARY_DIR}/shaders")
set(null_velocity_shaders)
foreach(shader mesh.vert mesh_hdr.frag composite.vert composite.frag bloom.frag flat.vert flat.frag)
  set(input "${null_velocity_parallax_SOURCE_DIR}/shaders/${shader}")
  set(output "${null_velocity_shader_dir}/${shader}.spv")
  add_custom_command(OUTPUT "${output}"
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${null_velocity_shader_dir}"
    COMMAND Vulkan::glslangValidator -V --target-env vulkan1.2 -o "${output}" "${input}"
    DEPENDS "${input}" VERBATIM)
  list(APPEND null_velocity_shaders "${output}")
endforeach()
add_custom_target(null_velocity_shaders_compile DEPENDS ${null_velocity_shaders})
add_dependencies(presentation null_velocity_shaders_compile)
target_compile_definitions(presentation PRIVATE NULL_VELOCITY_SHADER_DIR="${null_velocity_shader_dir}")
install(FILES ${null_velocity_shaders} DESTINATION share/null_velocity/shaders COMPONENT feral_runtime)
