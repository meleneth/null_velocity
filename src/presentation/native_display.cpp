#include "null_velocity/native_display.hpp"
#include <SDL3/SDL_vulkan.h>
#include <SDL3/SDL_error.h>
#include <SDL3/SDL_filesystem.h>
#include <utility>
#include <filesystem>
#include <fstream>
#include <stdexcept>

namespace presentation {
namespace {
std::vector<std::uint32_t> shader(const char* name) {
  // CMake compiles offline into the configured build directory.
  auto file=std::filesystem::path(NULL_VELOCITY_SHADER_DIR)/name;
  if(!std::filesystem::exists(file)) {
    if(const char* base=SDL_GetBasePath()) file=std::filesystem::path(base)/"../share/null_velocity/shaders"/name;
  }
  std::ifstream input(file,std::ios::binary|std::ios::ate);
  if(!input) throw std::runtime_error("missing Parallax shader "+file.string());
  const auto bytes=input.tellg();
  if(bytes<=0 || bytes%4!=0) throw std::runtime_error("invalid SPIR-V "+file.string());
  std::vector<std::uint32_t> result(static_cast<std::size_t>(bytes)/sizeof(std::uint32_t));
  input.seekg(0);if(!input.read(reinterpret_cast<char*>(result.data()),static_cast<std::streamsize>(bytes)))
    throw std::runtime_error("cannot read SPIR-V "+file.string());
  return result;
}
constexpr std::uint32_t capacity=196608U;
}
struct NativeDisplay::Impl {
  VkInstance instance{};
  VkSurfaceKHR surface{};
  std::unique_ptr<parallax::Renderer> renderer;
  std::unique_ptr<parallax::BatchLayer> layers;
  parallax::MeshHandle road,vehicle;
  parallax::TextureHandle pavement,alloy;
  ~Impl() {
    if(renderer) {try {renderer->wait_idle();} catch(...) {}}
    layers.reset();renderer.reset();
    if(surface) SDL_Vulkan_DestroySurface(instance,surface,nullptr);
    if(instance) vkDestroyInstance(instance,nullptr);
  }
  void init(SDL_Window* window) {
    Uint32 count{};
    const char* const* extensions=SDL_Vulkan_GetInstanceExtensions(&count);
    if(!extensions) throw std::runtime_error(SDL_GetError());
    VkApplicationInfo app{};
    app.sType=VK_STRUCTURE_TYPE_APPLICATION_INFO;app.pApplicationName="Velocity Null";app.apiVersion=VK_API_VERSION_1_2;
    VkInstanceCreateInfo info{};
    info.sType=VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;info.pApplicationInfo=&app;
    info.enabledExtensionCount=count;info.ppEnabledExtensionNames=extensions;
    if(vkCreateInstance(&info,nullptr,&instance)!=VK_SUCCESS) throw std::runtime_error("Vulkan instance creation failed");
    if(!SDL_Vulkan_CreateSurface(window,instance,nullptr,&surface)) throw std::runtime_error(SDL_GetError());
    const auto mesh_vertex=shader("mesh.vert.spv"),mesh_fragment=shader("mesh_hdr.frag.spv");
    const auto composite_vertex=shader("composite.vert.spv"),composite_fragment=shader("composite.frag.spv"),bloom=shader("bloom.frag.spv");
    renderer=std::make_unique<parallax::Renderer>(parallax::RendererConfig{instance,surface,mesh_vertex,mesh_fragment,
      {composite_vertex,composite_fragment,bloom}});
    parallax::BatchShaders batches;
    batches.color={shader("flat.vert.spv"),shader("flat.frag.spv")};
    layers=std::make_unique<parallax::BatchLayer>(std::move(batches),std::vector<std::byte>{},capacity);
    road=renderer->create_stream_mesh(capacity,capacity);
    vehicle=renderer->create_stream_mesh(capacity/4U,capacity/4U);
    constexpr std::array<std::uint8_t,4> white{255,255,255,255};
    constexpr std::array<std::uint8_t,4> rough{180,42,255,255},metal{75,185,255,255};
    pavement=renderer->upload_material({{1,1,white},{1,1,rough},{}});
    alloy=renderer->upload_material({{1,1,white},{1,1,metal},{}});
  }
};
NativeDisplay::NativeDisplay(SDL_Window* window):impl_(std::make_unique<Impl>()) {impl_->init(window);}
NativeDisplay::~NativeDisplay()=default;
void NativeDisplay::draw(const Camera& camera,const MeshBatch& batch,const parallax::Canvas& canvas,std::uint32_t background_count) {
  auto& s=*impl_;
  const std::array draws{parallax::Draw{s.road,s.pavement},parallax::Draw{s.vehicle,s.alloy}};
  const std::array updates{parallax::StreamUpdate{s.road,batch.road.data()},parallax::StreamUpdate{s.vehicle,batch.vehicle.data()}};
  const auto lights=batch.selected_lights(camera.eye);
  parallax::SceneLighting lighting;
  lighting.eye=native_vector(camera.eye);lighting.view_direction=native_vector(camera.forward*(-1.0));
  lighting.orthographic=false;lighting.points=lights;
  lighting.key_intensity=3.7F;lighting.ambient_intensity=1.2F;
  const parallax::Frame frame{native_camera(camera),draws,{.01F,.015F,.025F,1.0F},lighting,updates};
  const auto count=static_cast<std::uint32_t>(canvas.vertices().size());
  const parallax::BatchFrame overlay{canvas.vertices(),{0,background_count},{},{},{},{},{background_count,count-background_count},{}};
  const parallax::FrameLayers callbacks{
    [&](const parallax::LayerContext& context){s.layers->prepare(context,overlay);},
    [&](VkCommandBuffer command){s.layers->background(command);},{},
    [&](VkCommandBuffer command){s.layers->overlay(command);}
  };
  (void)s.renderer->render(frame,static_cast<std::uint32_t>(camera.width),static_cast<std::uint32_t>(camera.height),callbacks);
}
} // namespace presentation
