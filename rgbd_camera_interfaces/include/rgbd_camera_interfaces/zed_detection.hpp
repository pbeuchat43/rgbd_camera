// Copyright (c) 2026 Paul N. Beuchat. MIT License.
#pragma once

#include <rgbd_camera_interfaces/msg/capture_reference.hpp>
#include <std_msgs/msg/header.hpp>

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace rclcpp { class Node; }

namespace rgbd_camera {

struct ZedDetectionSettings {
  std::string mode = "off";
  std::string plugin = "librgbd_detector_zed_bridge.so";
  int wait_ms = 30;
  std::vector<std::string> model_profiles, model_paths, box_topics, track_topics;
};

struct ZedDetectionFrame {
  rgbd_camera_interfaces::msg::CaptureReference capture;
  std_msgs::msg::Header header;
  std::string calibration_id;
  uint32_t width = 0, height = 0;
};

struct ZedDetectionModel {
  std::string onnx_path;
  float score_threshold;
};

struct ZedDetectionBox {
  double x1, y1, x2, y2;
  int label;
  float score;
};

struct ZedDetectionBoxes {
  std::vector<ZedDetectionBox> boxes;
  std::string engine_sha256, inference_backend;
  bool truncated = false;
};

enum class ZedTrackState { Off, Tracking, Searching, Terminated };
enum class ZedTrackObservation { Unknown, Observed, Predicted };

struct ZedTrack {
  int id = -1, label = -1;
  ZedTrackState state = ZedTrackState::Off;
  ZedTrackObservation observation = ZedTrackObservation::Unknown;
  float confidence;
  std::optional<std::array<int32_t, 4>> box_2d_xyxy;
  using Point = std::array<double, 3>;
  std::optional<Point> position_m, velocity_m_s;
  std::optional<std::array<Point, 8>> box_3d_m;
};

struct ZedTrackBatch {
  std::string state, detail;
  std::string generation, positional_processing;
  std::string external_engine_sha256, external_inference_backend;
  int64_t sdk_image_ns = 0, handoff_wait_ns = 0;
  uint32_t submitted_boxes = 0, omitted_boxes = 0;
  bool sdk_tracking_ready = false, source_boxes_truncated = false, tracks_truncated = false;
  std::vector<ZedTrack> tracks;
};

// The detector-owned ROS plugin validates the full CaptureReference and model
// identity. The camera owns all SDK calls, exclusively on the capture worker.
// Camera and plugin are built together against this C++ ABI and ROS interfaces.
class ZedDetectionBridge {
 public:
  virtual ~ZedDetectionBridge() = default;
  virtual bool native_onnx() const = 0;
  virtual const std::vector<ZedDetectionModel>& models() const = 0;
  // Arm before publishing the RGB-D frame. After that publication, the owner
  // waits against the same deadline for every model while its grab is current.
  virtual void arm(const ZedDetectionFrame& frame) = 0;
  virtual std::vector<std::optional<ZedDetectionBoxes>> await_boxes() = 0;
  virtual bool cancelled() const = 0;
  virtual void cancel() = 0;
  virtual void publish(const ZedDetectionFrame& frame, std::size_t model, const ZedTrackBatch& batch) = 0;
};

inline constexpr auto kZedDetectionBridgeFactory = "rgbd_create_zed_detection_bridge_v1";
using ZedDetectionBridgeFactory = ZedDetectionBridge* (*)(rclcpp::Node&, const ZedDetectionSettings&);
std::unique_ptr<ZedDetectionBridge> load_zed_detection_bridge(rclcpp::Node& node,
                                                             const ZedDetectionSettings& settings);

}  // namespace rgbd_camera
