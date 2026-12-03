// Copyright (c) 2026 Paul N. Beuchat. MIT License.
#pragma once
#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace rgbd_camera {

struct Config {
  std::string backend = "oak";
  std::string device_id;
  std::string zed_depth_mode = "NEURAL", zed_depth_device = "GPU";
  std::string zed_settings_path;  // Directory with selected SN<serial>.conf
  std::string zed_video_usb_serial, zed_video_usb_port;
  std::string zed_odometry_mode = "off";
  int zed_capture_fps = 30;
  double fps = 10.0;
  int width = 0, height = 0;  // Both zero retain the backend's legacy profile.
  int depth_width = 0, depth_height = 0;  // D455 native grid; zero follows RGB.
  double pairing_tolerance_ms = 5.0;
  double max_frame_age_ms = 500.0;
  double startup_timeout_s = 30.0;
  double stall_timeout_s = 2.0;
  bool enable_imu = false;
  bool publish_images = false;
  bool publish_stereo = false;
  bool combine_imu = false;
  std::string timestamp_policy = "recover";  // SDK times: recover or strict (stop).
  int imu_rate_hz = 0;  // Zero keeps the backend's legacy rate selection.
  int mono_exposure_us = 0, mono_iso = 0;  // OAK only; zero keeps auto exposure.
  std::string optical_frame = "oak_rgb_optical_frame";
  std::string imu_frame = "oak_imu_native_frame";
  std::string left_frame = "oak_left_optical_frame", right_frame = "oak_right_optical_frame";
  void validate() const;
  int output_width() const { return width ? width : 640; }
  int output_height() const { return height ? height : (backend == "oak" ? 640 : 480); }
  int native_depth_width() const { return depth_width ? depth_width : output_width(); }
  int native_depth_height() const { return depth_height ? depth_height : output_height(); }
};

using RigidTransform = std::array<double, 16>;  // Row-major, metres; parent_from_child.
inline RigidTransform identity_transform() { return {1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1}; }
struct InternalExtrinsics {
  std::array<RigidTransform, 2> rgb_from_camera{identity_transform(), identity_transform()};
  RigidTransform rgb_from_imu = identity_transform();
  bool has_imu = false, rectified = false;
  void validate() const;
};
struct CameraModel {
  uint32_t width = 0, height = 0;
  std::array<double, 9> k{};
  std::vector<double> d;
  void validate() const;
};
// Internal SDK observation, before exposure-offset conversion. Zero device time
// means the SDK does not expose a raw clock for this stream (D455 RSUSB IMU).
// These diagnostics never replace acquisition timestamps in published products.
struct ClockReading {
  int64_t device_ns = 0, sdk_ns = 0;
};
struct StereoFrame {
  std::array<uint64_t, 2> sequence{};
  std::array<int64_t, 2> event_ns{}, midpoint_ns{}, exposure_ns{};
  int64_t received_ns = 0;
  std::array<CameraModel, 2> cameras;
  std::array<std::vector<uint8_t>, 2> pixels;
  std::string calibration_id;
  bool rectified = false;
  std::array<ClockReading, 2> clocks{};
};

struct Geometry {
  uint32_t width = 640, height = 640;
  std::array<double, 9> k{};
  // v1 supports aligned depth in a rectified virtual RGB camera only.
  std::string calibration_id;
  void validate() const;
};

struct Identity {
  std::string source_id, generation, clock_domain;
  std::string backend = "depthai-3.12.1";
  std::string usb_speed, imu_sensor;
  std::string imu_axes = "sensor_native";
  int64_t unix_offset_ns = 0;
  // Admission policy, not a measured clock-error bound. Images remain strict.
  int64_t imu_future_tolerance_ns = 0;
  std::shared_ptr<const InternalExtrinsics> extrinsics;
};

// A single successful grab, in the SDK IMAGE coordinate system.
struct ZedTracking {
  int64_t image_ns = 0, pose_ns = 0;
  std::string pose_state, odometry_state, fusion_state;
  bool valid = false;
  std::array<double, 3> translation_m{};
  std::array<double, 4> orientation_xyzw{};
};

struct Frame {
  std::optional<ZedTracking> tracking;
  uint64_t sequence = 0, depth_sequence = 0;
  int64_t acquisition_ns = 0, depth_acquisition_ns = 0, received_ns = 0;
  int64_t exposure_midpoint_ns = 0, exposure_duration_ns = 0;
  int64_t depth_exposure_midpoint_ns = 0, depth_exposure_duration_ns = 0;
  Geometry geometry;
  // Owned buffers: SDK storage is never retained/reused underneath a consumer.
  std::vector<uint8_t> bgr, depth_le;
  std::array<ClockReading, 2> clocks{};
};

enum class MotionKind { Accelerometer, Gyroscope };
struct Motion {
  MotionKind kind;
  uint64_t sequence;
  int64_t acquisition_ns, received_ns;
  std::array<double, 3> xyz;
  ClockReading clock{};
};

struct Products {
  std::unique_ptr<Frame> frame;
  std::unique_ptr<StereoFrame> stereo;
  std::vector<Motion> motion;  // OAK <=320 (16 messages x10 pairs), D455 <=20
  std::string diagnostic;  // bounded provider admission note, exposed in status
};

class StereoGate {
 public:
  explicit StereoGate(bool recover = false) : recover_(recover) {}
  std::optional<std::string> admit(const StereoFrame& pair, int64_t now_ns, int64_t max_age_ns);
  uint64_t gaps() const { return gaps_; }
  uint64_t clock_rejected() const { return clock_rejected_; }
  void reset_timing() { last_ns_ = {}; last_sequence_ = {}; }
 private:
  bool recover_;
  std::array<int64_t, 2> last_ns_{};
  std::array<std::optional<uint64_t>, 2> last_sequence_;
  std::string calibration_;
  uint64_t gaps_ = 0;
  uint64_t clock_rejected_ = 0;
};

struct ZedDetectionFrame;
class ZedDetectionBridge;
class Provider {
 public:
  virtual ~Provider() = default;
  virtual Identity start(const Config& config) = 0;
  // Nonblocking, bounded: one latest image pair and a small IMU batch.
  virtual Products poll() = 0;
  virtual void attach_zed_detection(ZedDetectionBridge*) { throw std::logic_error("provider does not support ZED object tracking"); }
  virtual void process_zed_detection(const ZedDetectionFrame&) {}
  virtual void stop() = 0;
};

struct DeviceDescriptor { std::string id, state, protocol; };
std::vector<DeviceDescriptor> discover_oak();  // never opens a device
std::unique_ptr<Provider> make_oak_provider();
std::vector<DeviceDescriptor> discover_realsense();  // probes controls, never starts capture
std::unique_ptr<Provider> make_realsense_provider();
std::vector<DeviceDescriptor> discover_zed();
std::unique_ptr<Provider> make_zed_provider();
std::vector<DeviceDescriptor> discover(const std::string& backend);
std::unique_ptr<Provider> make_provider(const std::string& backend);

int64_t monotonic_ns();
std::string read_identifier(const std::string& path);
std::string sha256(const std::string& bytes);

// Throws on contract/clock faults, returns a reason for recoverable pair rejection.
class PairGate {
 public:
  explicit PairGate(Config config);
  std::optional<std::string> admit(const Frame& frame, int64_t now_ns);
  uint64_t gaps() const { return gaps_; }
  uint64_t clock_rejected() const { return clock_rejected_; }
  void reset_timing() { last_sequence_.reset(); last_depth_sequence_.reset(); last_rgb_ns_ = last_depth_ns_ = 0; }
 private:
  Config config_;
  std::optional<uint64_t> last_sequence_, last_depth_sequence_;
  int64_t last_rgb_ns_ = 0, last_depth_ns_ = 0;
  std::optional<Geometry> geometry_;
  uint64_t gaps_ = 0;
  uint64_t clock_rejected_ = 0;
};

// Deduplicates repeated IMU reports; each sensor maintains independent progress.
class MotionGate {
 public:
  explicit MotionGate(int64_t future_tolerance_ns = 0, bool recover = false);
  bool admit(const Motion& sample, int64_t now_ns, int64_t max_age_ns);
  uint64_t gaps() const { return gaps_; }
  uint64_t clock_rejected() const { return clock_rejected_; }
  void reset_timing() { last_ns_ = {}; last_sequence_ = {}; }
 private:
  bool recover_;
  int64_t future_tolerance_ns_;
  std::array<int64_t, 2> last_ns_{};
  std::array<std::optional<uint64_t>, 2> last_sequence_;
  uint64_t gaps_ = 0;
  uint64_t clock_rejected_ = 0;
};
}  // namespace rgbd_camera
