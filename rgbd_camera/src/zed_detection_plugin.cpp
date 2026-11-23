// Copyright (c) 2026 Paul N. Beuchat. MIT License.
#include <rgbd_camera_interfaces/zed_detection.hpp>

#include <dlfcn.h>
#include <stdexcept>

namespace rgbd_camera {
std::unique_ptr<ZedDetectionBridge> load_zed_detection_bridge(rclcpp::Node& node,
                                                             const ZedDetectionSettings& settings) {
  if (settings.mode != "lucid_tracking" && settings.mode != "zed_onnx")
    throw std::invalid_argument("unknown ZED detection mode: " + settings.mode);
  if (settings.plugin.empty()) throw std::invalid_argument("ZED detection plugin is required");
  // Keep ROS subscription/message code resident for in-flight callbacks and
  // rclcpp's type support caches when a composed camera is stopped and reloaded.
  const auto close_library = [](void* handle) { dlclose(handle); };
  const std::unique_ptr<void, decltype(close_library)> library(
      dlopen(settings.plugin.c_str(), RTLD_NOW | RTLD_LOCAL | RTLD_NODELETE), close_library);
  if (!library) throw std::runtime_error("cannot load ZED detection bridge: " + std::string(dlerror()));
  dlerror();
  const auto factory = reinterpret_cast<ZedDetectionBridgeFactory>(dlsym(library.get(), kZedDetectionBridgeFactory));
  const auto* error = dlerror();
  if (error || !factory)
    throw std::runtime_error("missing ZED detection bridge v1 factory: " + std::string(error ? error : "null symbol"));
  std::unique_ptr<ZedDetectionBridge> bridge(factory(node, settings));
  if (!bridge) throw std::runtime_error("ZED detection bridge factory returned no bridge");
  return bridge;
}
}  // namespace rgbd_camera
