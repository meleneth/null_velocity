#pragma once
#include "null_velocity/world_mesh.hpp"
#include <parallax/canvas.hpp>
#include <memory>

struct SDL_Window;
namespace presentation {
class NativeDisplay {
public:
  explicit NativeDisplay(SDL_Window* window);
  ~NativeDisplay();
  NativeDisplay(const NativeDisplay&)=delete;
  NativeDisplay& operator=(const NativeDisplay&)=delete;
  void draw(const Camera& camera,const MeshBatch& batch,const parallax::Canvas& canvas,std::uint32_t background_count);
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace presentation
