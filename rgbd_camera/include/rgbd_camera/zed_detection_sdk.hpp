// Copyright (c) 2026 Paul N. Beuchat. MIT License.
#pragma once

#include <memory>

namespace sl { class Camera; }

namespace rgbd_camera {
class ZedDetectionBridge;
struct ZedDetectionFrame;

// Construct after SDK open. Destroy before SDK close, on the same worker.
class ZedDetection {
 public:
  ZedDetection(sl::Camera& camera, ZedDetectionBridge& bridge);
  ~ZedDetection();
  void process(const ZedDetectionFrame& frame);

 private:
  class Implementation;
  std::unique_ptr<Implementation> impl_;
};
}  // namespace rgbd_camera
