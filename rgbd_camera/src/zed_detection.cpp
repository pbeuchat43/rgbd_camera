// Copyright (c) 2026 Paul N. Beuchat. MIT License.
#include "rgbd_camera/zed_detection_sdk.hpp"
#include "rgbd_camera/provider.hpp"

#include <rgbd_camera_interfaces/zed_detection.hpp>
#include <sl/Camera.hpp>

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <set>
#include <stdexcept>

namespace rgbd_camera {
namespace {
constexpr size_t max_tracks = 256;
constexpr size_t max_native_pending = 8;
constexpr int64_t max_native_age_ns = 250000000;

void check(sl::ERROR_CODE result, const char* operation) {
  if (result != sl::ERROR_CODE::SUCCESS)
    throw std::runtime_error(std::string(operation) + ": " + sl::toString(result).c_str());
}

std::optional<sl::CustomBoxObjectData> sdk_box(const ZedDetectionBox& box, uint32_t width, uint32_t height) {
  const auto x1 = std::min(static_cast<unsigned>(std::floor(box.x1)), width - 1);
  const auto x2 = std::min(static_cast<unsigned>(std::ceil(box.x2)), width - 1);
  const auto y1 = std::min(static_cast<unsigned>(std::floor(box.y1)), height - 1);
  const auto y2 = std::min(static_cast<unsigned>(std::ceil(box.y2)), height - 1);
  if (x2 <= x1 || y2 <= y1) return std::nullopt;
  sl::CustomBoxObjectData output;
  output.bounding_box_2d = {{x1, y1}, {x2, y1}, {x2, y2}, {x1, y2}};
  output.unique_object_id = sl::generate_unique_id();
  output.label = box.label;
  output.probability = box.score;
  output.is_grounded = false;
  return output;
}

std::optional<ZedTrack::Point> xyz(const sl::float3& value, double to_metres) {
  if (!std::isfinite(value.x) || !std::isfinite(value.y) || !std::isfinite(value.z)) return std::nullopt;
  return ZedTrack::Point{value.x * to_metres, value.y * to_metres, value.z * to_metres};
}

ZedTrack track(const sl::ObjectData& object, const ZedDetectionFrame& frame, double to_metres,
               const std::set<std::string>& box_ids) {
  ZedTrack output;
  switch (object.tracking_state) {
    case sl::OBJECT_TRACKING_STATE::OFF:
    case sl::OBJECT_TRACKING_STATE::LAST: break;
    case sl::OBJECT_TRACKING_STATE::OK: output.state = ZedTrackState::Tracking; break;
    case sl::OBJECT_TRACKING_STATE::SEARCHING: output.state = ZedTrackState::Searching; break;
    case sl::OBJECT_TRACKING_STATE::TERMINATE: output.state = ZedTrackState::Terminated; break;
  }
  if (output.state != ZedTrackState::Off && object.id >= 0) output.id = object.id;
  if (output.state == ZedTrackState::Searching || output.state == ZedTrackState::Terminated)
    output.observation = ZedTrackObservation::Predicted;
  else if (!box_ids.empty() && box_ids.count(object.unique_object_id.c_str()))
    output.observation = ZedTrackObservation::Observed;
  output.label = object.raw_label;
  output.confidence = std::isfinite(object.confidence) && object.confidence >= 0 && object.confidence <= 100
      ? object.confidence / 100.0f : std::numeric_limits<float>::quiet_NaN();

  if (object.bounding_box_2d.size() == 4) {
    uint32_t x1 = frame.width, y1 = frame.height, x2 = 0, y2 = 0;
    for (const auto& corner : object.bounding_box_2d) {
      x1 = std::min(x1, corner.x); y1 = std::min(y1, corner.y);
      x2 = std::max(x2, corner.x); y2 = std::max(y2, corner.y);
    }
    if (x2 < frame.width && y2 < frame.height && x1 < x2 && y1 < y2)
      output.box_2d_xyxy = {int32_t(x1), int32_t(y1), int32_t(x2), int32_t(y2)};
  }
  output.position_m = xyz(object.position, to_metres);
  output.velocity_m_s = xyz(object.velocity, to_metres);
  if (object.bounding_box.size() == 8) {
    std::array<ZedTrack::Point, 8> corners;
    size_t count = 0;
    for (const auto& corner : object.bounding_box) {
      const auto point = xyz(corner, to_metres);
      if (!point) break;
      corners[count++] = *point;
    }
    if (count == corners.size()) output.box_3d_m = corners;
  }
  return output;
}
}  // namespace

class ZedDetection::Implementation {
 public:
  Implementation(sl::Camera& camera, ZedDetectionBridge& bridge)
      : camera_(camera), bridge_(bridge), objects_(bridge.models().size()) {
    const auto init = camera_.getInitParameters();
    if (init.coordinate_system != sl::COORDINATE_SYSTEM::IMAGE ||
        (init.coordinate_units != sl::UNIT::METER && init.coordinate_units != sl::UNIT::MILLIMETER))
      throw std::runtime_error("ZED object tracking requires IMAGE axes and metres or millimetres");
    to_metres_ = init.coordinate_units == sl::UNIT::METER ? 1.0 : 0.001;
    const auto resolution = camera_.getCameraInformation().camera_configuration.resolution;
    width_ = resolution.width; height_ = resolution.height;
    try {
      if (!camera_.isPositionalTrackingEnabled()) {
        sl::PositionalTrackingParameters parameters;
        parameters.mode = sl::POSITIONAL_TRACKING_MODE::GEN_3;
        parameters.enable_area_memory = false;
        parameters.enable_imu_fusion = true;
        check(camera_.enablePositionalTracking(parameters), "enable SDK positional processing for object tracking");
        owns_position_ = true;
      }
      start_instances();
    } catch (...) {
      stop();
      throw;
    }
  }

  ~Implementation() { stop(); }

  void process(const ZedDetectionFrame& frame) {
    if (bridge_.cancelled()) return;
    if (frame.width != width_ || frame.height != height_)
      throw std::runtime_error("ZED object tracking requires original rectified-left pixel geometry");
    if (frame.capture.generation != capture_generation_) {
      if (!capture_generation_.empty()) {
        stop_instances();
        start_instances();
      }
      capture_generation_ = frame.capture.generation;
    }
    const uint64_t sdk_ns = camera_.getTimestamp(sl::TIME_REFERENCE::IMAGE).getNanoseconds();
    if (sdk_ns <= last_sdk_ns_ || sdk_ns > uint64_t(std::numeric_limits<int64_t>::max()))
      throw std::runtime_error("invalid or non-increasing ZED grab timestamp during object tracking");
    last_sdk_ns_ = sdk_ns;
    if (bridge_.native_onnx()) process_native(frame, sdk_ns);
    else process_external(frame, sdk_ns);
  }

 private:
  void start_instances() {
    generation_ = read_identifier("/proc/sys/kernel/random/uuid");
    last_sdk_ns_ = 0;
    native_pending_.clear();
    for (const auto& model : bridge_.models()) {
      const auto id = enabled_;
      sl::ObjectDetectionParameters params;
      params.instance_module_id = id;
      params.enable_tracking = true;
      params.enable_segmentation = false;
      params.filtering_mode = sl::OBJECT_FILTERING_MODE::NONE;
      // The SDK can report a prediction as OK during the grace period. Use
      // tracking states without an added OK grace period.
      params.prediction_timeout_s = 0.0f;
      params.detection_model = bridge_.native_onnx() ? sl::OBJECT_DETECTION_MODEL::CUSTOM_YOLOLIKE_BOX_OBJECTS
                                                    : sl::OBJECT_DETECTION_MODEL::CUSTOM_BOX_OBJECTS;
      if (bridge_.native_onnx()) params.custom_onnx_file = model.onnx_path.c_str();
      check(camera_.enableObjectDetection(params), "enable ZED object tracking instance");
      ++enabled_;
      if (bridge_.native_onnx()) {
        sl::CustomObjectDetectionRuntimeParameters runtime;
        runtime.object_detection_properties.detection_confidence_threshold = model.score_threshold * 100.0f;
        runtime.object_detection_properties.is_grounded = false;
        check(camera_.setCustomObjectDetectionRuntimeParameters(runtime, id), "set ZED ONNX detection settings");
      }
    }
  }

  void stop_instances() {
    while (enabled_ > 0) {
      const auto id = --enabled_;
      camera_.disableObjectDetection(id);
      objects_[id] = sl::Objects{};
    }
  }

  void stop() {
    stop_instances();
    if (owns_position_) camera_.disablePositionalTracking();
  }

  ZedTrackBatch batch(uint64_t sdk_ns, const char* state, const char* detail = "") const {
    ZedTrackBatch result;
    result.generation = generation_;
    result.positional_processing = owns_position_ ? "zed_gen3_vio_private" : "zed_existing_session";
    result.sdk_image_ns = int64_t(sdk_ns);
    result.state = state;
    result.detail = detail;
    return result;
  }

  void fill_tracks(ZedTrackBatch& result, const sl::Objects& objects, const ZedDetectionFrame& frame,
                   const std::set<std::string>& box_ids = {}) const {
    result.sdk_tracking_ready = objects.is_tracked;
    result.tracks_truncated = objects.object_list.size() > max_tracks;
    const auto count = std::min(objects.object_list.size(), max_tracks);
    result.tracks.reserve(count);
    for (size_t i = 0; i < count; ++i) result.tracks.push_back(track(objects.object_list[i], frame, to_metres_, box_ids));
  }

  void process_external(const ZedDetectionFrame& frame, uint64_t sdk_ns) {
    const auto started = monotonic_ns();
    const auto boxes = bridge_.await_boxes();
    const auto wait_ns = monotonic_ns() - started;
    if (bridge_.cancelled()) return;
    if (camera_.getTimestamp(sl::TIME_REFERENCE::IMAGE).getNanoseconds() != sdk_ns)
      throw std::runtime_error("ZED grab advanced during object tracking handoff");
    for (unsigned i = 0; i < objects_.size(); ++i) {
      const auto& input = boxes.at(i);
      auto result = batch(sdk_ns, input ? "ok" : "external_boxes_timeout");
      result.handoff_wait_ns = wait_ns;
      if (input) {
        result.external_engine_sha256 = input->engine_sha256;
        result.external_inference_backend = input->inference_backend;
        result.source_boxes_truncated = input->truncated;
        std::vector<sl::CustomBoxObjectData> sdk_boxes;
        std::set<std::string> box_ids;
        for (const auto& box : input->boxes) {
          auto converted = sdk_box(box, frame.width, frame.height);
          if (!converted) { ++result.omitted_boxes; continue; }
          box_ids.insert(converted->unique_object_id.c_str());
          sdk_boxes.push_back(std::move(*converted));
        }
        result.submitted_boxes = sdk_boxes.size();
        check(camera_.ingestCustomBoxObjects(sdk_boxes, i), "ingest Lucid boxes into ZED");
        auto& objects = objects_[i];
        check(camera_.retrieveObjects(objects, i), "retrieve ZED tracks for Lucid boxes");
        if (objects.is_new && objects.timestamp.getNanoseconds() == sdk_ns) {
          fill_tracks(result, objects, frame, box_ids);
        } else {
          result.state = "sdk_result_unavailable";
          result.detail = "no_new_sdk_result_for_current_grab";
        }
      }
      bridge_.publish(frame, i, result);
    }
  }

  void expire_native_front(const char* detail) {
    const auto& pending = native_pending_.front();
    bridge_.publish(pending.frame, 0, batch(pending.sdk_ns, "sdk_result_expired", detail));
    native_pending_.pop_front();
  }

  void process_native(const ZedDetectionFrame& frame, uint64_t sdk_ns) {
    const auto now = monotonic_ns();
    while (!native_pending_.empty() && (native_pending_.size() >= max_native_pending ||
            now - native_pending_.front().frame.capture.received_ns > max_native_age_ns))
      expire_native_front("sdk_result_deadline");
    native_pending_.push_back({sdk_ns, frame});
    auto& objects = objects_.front();
    check(camera_.retrieveObjects(objects), "retrieve ZED ONNX tracking result");
    if (!objects.is_new) return;
    const auto stamp = objects.timestamp.getNanoseconds();
    const auto matched = std::find_if(native_pending_.begin(), native_pending_.end(),
                                      [stamp](const auto& pending) { return pending.sdk_ns == stamp; });
    if (matched == native_pending_.end()) return;
    while (native_pending_.front().sdk_ns != stamp) expire_native_front("sdk_result_skipped");
    const auto& pending = native_pending_.front();
    auto result = batch(stamp, "ok");
    if (monotonic_ns() - pending.frame.capture.received_ns > max_native_age_ns) {
      expire_native_front("sdk_result_deadline");
      return;
    }
    fill_tracks(result, objects, pending.frame);
    bridge_.publish(pending.frame, 0, result);
    native_pending_.pop_front();
  }

  struct NativePending { uint64_t sdk_ns; ZedDetectionFrame frame; };
  sl::Camera& camera_;
  ZedDetectionBridge& bridge_;
  std::vector<sl::Objects> objects_;
  std::deque<NativePending> native_pending_;
  bool owns_position_ = false;
  unsigned enabled_ = 0;
  uint32_t width_ = 0, height_ = 0;
  double to_metres_ = 1.0;
  std::string capture_generation_, generation_;
  uint64_t last_sdk_ns_ = 0;
};

ZedDetection::ZedDetection(sl::Camera& camera, ZedDetectionBridge& bridge)
    : impl_(std::make_unique<Implementation>(camera, bridge)) {}
ZedDetection::~ZedDetection() = default;
void ZedDetection::process(const ZedDetectionFrame& frame) { impl_->process(frame); }
}  // namespace rgbd_camera
