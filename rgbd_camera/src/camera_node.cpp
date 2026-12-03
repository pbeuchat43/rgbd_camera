// Copyright (c) 2026 Paul N. Beuchat. MIT License.
#include "rgbd_camera/camera_node.hpp"
#include "rgbd_camera/odometry_output.hpp"
#include "rgbd_camera/clock_recovery.hpp"
#include <rgbd_camera_interfaces/zed_detection.hpp>
#include <rgbd_camera_interfaces/msg/frame.hpp>
#include <rgbd_camera_interfaces/msg/zed_tracking_sample.hpp>
#include <rgbd_camera_interfaces/msg/motion.hpp>
#include <rgbd_camera_interfaces/msg/status.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <atomic>
#include <chrono>
#include <mutex>
#include <thread>

namespace rgbd_camera {
namespace {
using FrameMessage = rgbd_camera_interfaces::msg::Frame;
using TrackingMessage = rgbd_camera_interfaces::msg::ZedTrackingSample;
using MotionMessage = rgbd_camera_interfaces::msg::Motion;
using StatusMessage = rgbd_camera_interfaces::msg::Status;
using CaptureReference = rgbd_camera_interfaces::msg::CaptureReference;

template<class T> T setting(rclcpp::Node& node, const char* name, T value, const char* description) {
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true; descriptor.description = description;
  return node.declare_parameter<T>(name, value, descriptor);
}
sensor_msgs::msg::CameraInfo camera_info(const Geometry& geometry, const std_msgs::msg::Header& header) {
  sensor_msgs::msg::CameraInfo info;
  info.header = header; info.width = geometry.width; info.height = geometry.height;
  info.k = geometry.k; info.distortion_model = "plumb_bob"; info.d.assign(5, 0.0);
  info.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  info.p = {geometry.k[0], 0, geometry.k[2], 0, 0, geometry.k[4], geometry.k[5], 0, 0, 0, 1, 0};
  return info;
}
}

class CameraNode::Implementation {
 public:
  Implementation(CameraNode& node, std::unique_ptr<Provider> provider)
      : node_(node), provider_(std::move(provider)) {
    if (node.get_parameter("use_sim_time").as_bool())
      throw std::runtime_error("physical acquisition cannot use simulated ROS time");
    config_.backend = setting<std::string>(node, "backend", "oak", "Explicit camera family: oak, realsense or zed");
    config_.device_id = setting<std::string>(node, "device_id", "", "Exact device ID within the selected backend, or require exactly one device");
    config_.fps = setting<double>(node, "fps", 10.0, "RGB/depth rate request, 1..60 Hz; D455 above 30 uses native 60 Hz");
    config_.width = setting<int>(node, "width", 0, "Output width; both dimensions zero retain the backend default");
    config_.height = setting<int>(node, "height", 0, "Output height; 1280x720 supports up to 30 Hz");
    config_.depth_width = setting<int>(node, "depth_width", 0, "D455 native depth width; zero follows RGB");
    config_.depth_height = setting<int>(node, "depth_height", 0, "D455 native depth height; stereo requires 640x480");
    config_.pairing_tolerance_ms = setting<double>(node, "pairing_tolerance_ms", 5.0,
        "Maximum accepted RGB/depth skew, 0.1..50 ms and below half a frame period");
    config_.max_frame_age_ms = setting<double>(node, "max_frame_age_ms", 500.0,
        "Maximum accepted acquisition age, 10..2000 ms");
    config_.startup_timeout_s = setting<double>(node, "startup_timeout_s", 30.0,
        "First raw pair deadline, 5..120 seconds; SDK opening itself is synchronous");
    config_.stall_timeout_s = setting<double>(node, "stall_timeout_s", 2.0,
        "Raw acquisition silence deadline, 1..30 seconds; does not count rejected pairs as silence");
    config_.enable_imu = setting<bool>(node, "enable_imu", false, "Enable raw accel and gyro from the same camera session");
    config_.publish_images = setting<bool>(node, "publish_images", false, "Also publish standard RGB/depth topics (copies)");
    config_.publish_stereo = setting<bool>(node, "publish_stereo", false, "Export calibrated 30 Hz mono stereo from the sole device session");
    config_.combine_imu = setting<bool>(node, "combine_imu", false, "Interpolate acceleration at gyro timestamps with bounded brackets");
    config_.timestamp_policy = setting<std::string>(node, "timestamp_policy", "recover",
        "SDK timestamps: recover drops invalid samples and restarts timing generations; strict stops on clock faults");
    config_.imu_rate_hz = setting<int>(node, "imu_rate_hz", 0, "OAK raw rate request 100/200; zero preserves backend defaults");
    config_.mono_exposure_us = setting<int>(node, "mono_exposure_us", 0, "OAK stereo manual exposure; zero preserves auto exposure");
    config_.mono_iso = setting<int>(node, "mono_iso", 0, "OAK stereo manual ISO paired with mono_exposure_us");
    config_.zed_odometry_mode = setting<std::string>(node, "zed_odometry_mode", "off", "Same-session GEN_3: off, vo or vio");
    config_.zed_depth_mode = setting<std::string>(node, "zed_depth_mode", "NEURAL", "ZED depth mode: NEURAL or NEURAL_LIGHT");
    config_.zed_depth_device = setting<std::string>(node, "zed_depth_device", "GPU", "ZED depth processor: GPU or experimental PVA");
    config_.zed_capture_fps = setting<int>(node, "zed_capture_fps", 30, "Native ZED rate: 30 or 60 for 30 Hz output");
    config_.zed_video_usb_port = setting<std::string>(node, "zed_video_usb_port", "", "Optional selected UVC USB topology port");
    config_.zed_video_usb_serial = setting<std::string>(node, "zed_video_usb_serial", "", "Optional selected UVC USB descriptor serial");
    config_.zed_settings_path = setting<std::string>(node, "zed_settings_path", "", "Staged factory calibration directory");
    config_.optical_frame = setting<std::string>(node, "optical_frame", config_.backend + "_rgb_optical_frame", "Rectified RGB optical frame");
    config_.imu_frame = setting<std::string>(node, "imu_frame", config_.backend == "oak" ? "oak_imu_native_frame" : config_.backend + "_imu_frame",
        "Backend-declared IMU axes and origin; no mounting transform implied");
    config_.left_frame = setting<std::string>(node, "left_frame", config_.backend + "_left_optical_frame", "Left stereo optical frame");
    config_.right_frame = setting<std::string>(node, "right_frame", config_.backend + "_right_optical_frame", "Right stereo optical frame");
    config_.validate();
    if (config_.publish_stereo) odometry_output_ = std::make_unique<OdometryOutput>(node, config_);
    if (!provider_) provider_ = make_provider(config_.backend);
    ZedDetectionSettings settings;
    settings.mode = setting<std::string>(node, "zed_detection_mode", "off", "off, lucid_tracking or zed_onnx");
    if (settings.mode != "off") {
      if (config_.backend != "zed") throw std::runtime_error("ZED tracking requires the ZED camera backend");
      settings.plugin = setting<std::string>(node, "zed_detection_plugin", settings.plugin, "Detector bridge library");
      settings.wait_ms = setting<int>(node, "zed_detection_wait_ms", 30, "External detection handoff timeout");
      using Strings = std::vector<std::string>;
      settings.model_profiles = setting<Strings>(node, "zed_detection_model_profiles", {}, "Ordered detector descriptors");
      settings.model_paths = setting<Strings>(node, "zed_detection_model_paths", {}, "Ordered native ONNX models");
      settings.box_topics = setting<Strings>(node, "zed_detection_box_topics", {}, "Ordered Lucid capture detection topics");
      settings.track_topics = setting<Strings>(node, "zed_detection_track_topics", {}, "Ordered output track topics");
      detection_bridge_ = load_zed_detection_bridge(node, settings);
      provider_->attach_zed_detection(detection_bridge_.get());
    }
    const auto image_qos = rclcpp::SensorDataQoS().keep_last(1);
    if (config_.zed_odometry_mode != "off")
      tracking_ = node.create_publisher<TrackingMessage>("~/zed_tracking_sample", rclcpp::QoS(10));
    frames_ = node.create_publisher<FrameMessage>("~/frames", image_qos);
    status_publisher_ = node.create_publisher<StatusMessage>("~/status", rclcpp::QoS(1).best_effort());
    if (config_.publish_images) {
      rgb_ = node.create_publisher<sensor_msgs::msg::Image>("~/rgb/image_rect", image_qos);
      depth_ = node.create_publisher<sensor_msgs::msg::Image>("~/depth/image_rect", image_qos);
      rgb_info_ = node.create_publisher<sensor_msgs::msg::CameraInfo>("~/rgb/camera_info", image_qos);
      depth_info_ = node.create_publisher<sensor_msgs::msg::CameraInfo>("~/depth/camera_info", image_qos);
    }
    if (config_.enable_imu) {
      accel_ = node.create_publisher<MotionMessage>("~/imu/accel_sample", rclcpp::SensorDataQoS().keep_last(4));
      gyro_ = node.create_publisher<MotionMessage>("~/imu/gyro_sample", rclcpp::SensorDataQoS().keep_last(4));
      accel_standard_ = node.create_publisher<sensor_msgs::msg::Imu>("~/imu/accel", rclcpp::SensorDataQoS().keep_last(4));
      gyro_standard_ = node.create_publisher<sensor_msgs::msg::Imu>("~/imu/gyro", rclcpp::SensorDataQoS().keep_last(4));
    }
    status_.state = "starting"; status_.imu_enabled = config_.enable_imu;
    status_.timestamp_policy = config_.timestamp_policy; status_.clock_state = "stable";
    status_.imu_state = config_.enable_imu ? "starting" : "disabled";
    status_.stereo_enabled = config_.publish_stereo;
    status_.stereo_state = config_.publish_stereo ? "starting" : "disabled";
    status_.combined_imu_enabled = config_.combine_imu;
    status_.combined_imu_state = config_.combine_imu ? "starting" : "disabled";
    status_.pairing_tolerance_ns = int64_t(config_.pairing_tolerance_ms * 1e6);
    status_.max_frame_age_ns = int64_t(config_.max_frame_age_ms * 1e6);
    timer_ = node.create_wall_timer(std::chrono::milliseconds(200), [this] { publish_status(); });
    worker_ = std::thread([this] { run(); });
  }
  ~Implementation() {
    timer_->cancel();
    stopping_ = true;
    if (detection_bridge_) detection_bridge_->cancel();
    if (worker_.joinable()) worker_.join();
  }

 private:
  CaptureReference reference(const std::string& stream, uint64_t sequence, int64_t acquired, int64_t received) const {
    CaptureReference result;
    result.source_id = identity_.source_id; result.generation = identity_.generation;
    result.stream_id = stream;
    result.sequence = sequence; result.acquisition_ns = acquired; result.received_ns = received;
    result.clock_domain = identity_.clock_domain; result.unix_offset_ns = identity_.unix_offset_ns;
    return result;
  }
  std_msgs::msg::Header header(int64_t acquired, const std::string& frame) const {
    std_msgs::msg::Header result;
    result.frame_id = frame; result.stamp = rclcpp::Time(acquired + identity_.unix_offset_ns);
    return result;
  }
  void publish_frame(std::unique_ptr<Frame> input) {
    auto output = std::make_unique<FrameMessage>();
    output->capture = reference("rgbd", input->sequence, input->acquisition_ns, input->received_ns);
    output->capture.exposure_midpoint_ns = input->exposure_midpoint_ns;
    output->capture.exposure_duration_ns = input->exposure_duration_ns;
    if (input->tracking && tracking_) {
      const auto& value = *input->tracking;
      TrackingMessage sample;
      sample.header = header(value.image_ns, config_.optical_frame);
      sample.capture = output->capture;
      sample.calibration_id = input->geometry.calibration_id;
      sample.mode = config_.zed_odometry_mode;
      sample.sdk_image_ns = value.image_ns;
      sample.sdk_pose_ns = value.pose_ns;
      sample.pose_state = value.pose_state;
      sample.odometry_state = value.odometry_state;
      sample.fusion_state = value.fusion_state;
      sample.pose_valid = value.valid;
      sample.pose.position.x = value.translation_m[0];
      sample.pose.position.y = value.translation_m[1];
      sample.pose.position.z = value.translation_m[2];
      sample.pose.orientation.x = value.orientation_xyzw[0];
      sample.pose.orientation.y = value.orientation_xyzw[1];
      sample.pose.orientation.z = value.orientation_xyzw[2];
      sample.pose.orientation.w = value.orientation_xyzw[3];
      tracking_->publish(sample);
    }
    output->depth_sequence = input->depth_sequence; output->depth_acquisition_ns = input->depth_acquisition_ns;
    output->depth_exposure_midpoint_ns = input->depth_exposure_midpoint_ns;
    output->depth_exposure_duration_ns = input->depth_exposure_duration_ns;
    output->skew_ns = input->depth_acquisition_ns - input->acquisition_ns;
    output->pairing_tolerance_ns = int64_t(config_.pairing_tolerance_ms * 1e6);
    output->calibration_id = input->geometry.calibration_id; output->backend = identity_.backend;
    output->alignment = "aligned_to_rgb"; output->depth_convention = "optical_z";
    output->depth_unit_m = 0.001; output->invalid_depth_value = 0;
    output->rgb.header = header(input->acquisition_ns, config_.optical_frame);
    output->depth.header = header(input->depth_acquisition_ns, config_.optical_frame);
    output->rgb.width = output->depth.width = input->geometry.width;
    output->rgb.height = output->depth.height = input->geometry.height;
    output->rgb.encoding = "bgr8"; output->depth.encoding = "16UC1";
    output->rgb.step = input->geometry.width * 3; output->depth.step = input->geometry.width * 2;
    output->rgb.data = std::move(input->bgr); output->depth.data = std::move(input->depth_le);
    output->rgb_info = camera_info(input->geometry, output->rgb.header);
    output->depth_info = camera_info(input->geometry, output->depth.header);
    if (rgb_) {
      const auto demanded = [](const auto& publisher) {
        return publisher->get_subscription_count() + publisher->get_intra_process_subscription_count() > 0;
      };
      if (demanded(rgb_)) rgb_->publish(output->rgb);
      if (demanded(depth_)) depth_->publish(output->depth);
      if (demanded(rgb_info_)) rgb_info_->publish(output->rgb_info);
      if (demanded(depth_info_)) depth_info_->publish(output->depth_info);
    }
    if (detection_bridge_) {
      ZedDetectionFrame admitted{output->capture, output->rgb.header, output->calibration_id,
                                 output->rgb.width, output->rgb.height};
      detection_bridge_->arm(admitted);
      frames_->publish(std::move(output));
      provider_->process_zed_detection(admitted);
    } else {
      frames_->publish(std::move(output));
    }
  }
  void publish_motion(const Motion& input) {
    auto output = std::make_unique<MotionMessage>();
    const bool accelerometer = input.kind == MotionKind::Accelerometer;
    const auto sequence = accelerometer ? ++accel_sequence_ : ++gyro_sequence_;
    output->capture = reference(accelerometer ? "accel" : "gyro", sequence, input.acquisition_ns, input.received_ns);
    output->sensor_sequence = input.sequence;
    output->future_tolerance_ns = identity_.imu_future_tolerance_ns;
    output->sensor = identity_.imu_sensor; output->axes = identity_.imu_axes;
    output->sample.header = header(input.acquisition_ns, config_.imu_frame);
    output->sample.orientation_covariance[0] = -1;
    output->sample.angular_velocity_covariance[0] = -1;
    output->sample.linear_acceleration_covariance[0] = -1;
    if (input.kind == MotionKind::Accelerometer) {
      output->kind = "accelerometer";
      output->sample.linear_acceleration.x = input.xyz[0];
      output->sample.linear_acceleration.y = input.xyz[1];
      output->sample.linear_acceleration.z = input.xyz[2];
      output->sample.linear_acceleration_covariance.fill(0); // covariance unknown
      accel_standard_->publish(output->sample); accel_->publish(std::move(output));
    } else {
      output->kind = "gyroscope";
      output->sample.angular_velocity.x = input.xyz[0];
      output->sample.angular_velocity.y = input.xyz[1];
      output->sample.angular_velocity.z = input.xyz[2];
      output->sample.angular_velocity_covariance.fill(0);
      gyro_standard_->publish(output->sample); gyro_->publish(std::move(output));
    }
  }
  void publish_status() {
    StatusMessage output;
    { std::lock_guard<std::mutex> guard(mutex_); output = status_; }
    output.header.stamp = node_.now(); output.observed_ns = monotonic_ns();
    output.expires_after_ns = 1000000000;
    if (output.state == "streaming" && output.observed_ns - output.last_acquisition_ns > output.max_frame_age_ns) {
      output.state = "unavailable";
      if (output.detail.empty()) output.detail = "no_recent_accepted_pair";
    }
    if (output.imu_enabled && output.state != "error") {
      output.imu_state = (output.last_accel_ns > 0 && output.last_gyro_ns > 0 &&
        output.observed_ns - std::min(output.last_accel_ns, output.last_gyro_ns) <= output.max_frame_age_ns)
        ? "streaming" : "unavailable";
    }
    if (output.stereo_enabled) output.stereo_state = output.state != "error" && output.last_stereo_ns > 0 &&
      output.observed_ns - output.last_stereo_ns <= output.max_frame_age_ns ? "streaming" : "unavailable";
    if (output.combined_imu_enabled) output.combined_imu_state = output.state != "error" && output.last_combined_imu_ns > 0 &&
      output.observed_ns - output.last_combined_imu_ns <= output.max_frame_age_ns ? "streaming" : "unavailable";
    status_publisher_->publish(output);
  }
  void run() {
    try {
      identity_ = provider_->start(config_);
      // The provider synchronously opens hardware and can initialize model engines.
      // Start the first-pair deadline once the acquisition session exists.
      const auto started = monotonic_ns();
      if (odometry_output_) odometry_output_->start(identity_);
      {
        std::lock_guard<std::mutex> guard(mutex_);
        status_.source_id = identity_.source_id; status_.generation = identity_.generation;
        status_.clock_domain = identity_.clock_domain; status_.backend = identity_.backend;
        status_.usb_speed = identity_.usb_speed; status_.imu_sensor = identity_.imu_sensor;
      }
      PairGate pairs(config_); MotionGate motion(identity_.imu_future_tolerance_ns, config_.timestamp_policy == "recover");
      StereoGate stereo(config_.timestamp_policy == "recover");
      ClockRecovery clock(config_, identity_.imu_future_tolerance_ns);
      uint64_t clock_epoch = 0, held_motion = 0, held_images = 0;
      std::unique_ptr<ImuCombiner> combiner;
      if (config_.combine_imu) combiner = std::make_unique<ImuCombiner>(config_.backend == "oak" ? 10000000 : 50000000);
      int64_t last_raw = 0;
      while (!stopping_ && rclcpp::ok(node_.get_node_base_interface()->get_context())) {
        auto products = provider_->poll();
        const auto now = monotonic_ns();
        if (products.motion.size() > (config_.backend == "oak" ? 320u : 20u)) throw std::runtime_error("provider exceeded motion batch bound");
        if (products.frame) {
          last_raw = now;
          std::lock_guard<std::mutex> guard(mutex_);
          ++status_.pairs_received; status_.last_pair_received_ns = products.frame->received_ns;
        }
        const bool hold = clock.inspect(products, now);
        if (clock.discontinuities() != clock_epoch) {
          clock_epoch = clock.discontinuities();
          identity_.generation = read_identifier("/proc/sys/kernel/random/uuid");
          pairs.reset_timing(); motion.reset_timing(); stereo.reset_timing();
          if (combiner) combiner->reset_timing();
          if (odometry_output_) odometry_output_->start(identity_);
          std::lock_guard<std::mutex> guard(mutex_);
          status_.generation = identity_.generation;
          status_.last_acquisition_ns = status_.last_accel_ns = status_.last_gyro_ns = 0;
          status_.last_stereo_ns = status_.last_combined_imu_ns = 0;
        }
        if (hold) {
          held_motion += products.motion.size();
          held_images += (products.frame ? 2 : 0) + (products.stereo ? 2 : 0);
          products.frame.reset(); products.stereo.reset(); products.motion.clear();
          std::lock_guard<std::mutex> guard(mutex_);
          status_.state = "unavailable"; status_.detail = "clock_recovering";
        }
        if (products.stereo) {
          if (!odometry_output_) throw std::runtime_error("provider emitted disabled stereo");
          const auto reason = stereo.admit(*products.stereo, now, int64_t(config_.max_frame_age_ms * 1e6));
          {
            std::lock_guard<std::mutex> guard(mutex_);
            status_.stereo_sequence_gaps = stereo.gaps();
            if (reason) { ++status_.stereo_rejected; status_.detail = *reason; }
            else { ++status_.stereo_pairs; status_.last_stereo_ns = std::max(products.stereo->midpoint_ns[0], products.stereo->midpoint_ns[1]); }
          }
          if (!reason) odometry_output_->stereo(std::move(products.stereo));
        }
        if (!products.frame && !last_raw && !products.diagnostic.empty()) {
          std::lock_guard<std::mutex> guard(mutex_);
          status_.detail = products.diagnostic.substr(0,1024);
        }
        if (products.frame) {
          const auto reason = pairs.admit(*products.frame, now);
          {
            std::lock_guard<std::mutex> guard(mutex_);
            status_.sequence_gaps = pairs.gaps();
            status_.last_skew_ns = products.frame->depth_acquisition_ns - products.frame->acquisition_ns;
            status_.detail = reason.value_or(products.diagnostic.substr(0,1024));
            if (reason) {
              status_.detail += " rgb_age_ns=" + std::to_string(now - products.frame->acquisition_ns) +
                  " depth_age_ns=" + std::to_string(now - products.frame->depth_acquisition_ns);
            }
            if (reason) { ++status_.rejected_pairs; if (status_.frames == 0) status_.state = "unavailable"; }
            else { ++status_.frames; status_.last_acquisition_ns = products.frame->acquisition_ns; status_.state = "streaming"; }
          }
          if (!reason) publish_frame(std::move(products.frame));
        }
        for (const auto& sample : products.motion) {
          if (!config_.enable_imu) throw std::runtime_error("provider emitted disabled IMU output");
          if (!motion.admit(sample, monotonic_ns(), int64_t(config_.max_frame_age_ms * 1e6))) continue;
          publish_motion(sample);
          if (combiner) combiner->push(sample);
          std::lock_guard<std::mutex> guard(mutex_);
          status_.imu_sequence_gaps = motion.gaps();
          if (sample.kind == MotionKind::Accelerometer) { ++status_.accel_samples; status_.last_accel_ns = sample.acquisition_ns; }
          else { ++status_.gyro_samples; status_.last_gyro_ns = sample.acquisition_ns; }
        }
        if (combiner) {
          const auto combined = combiner->drain(monotonic_ns(), int64_t(config_.max_frame_age_ms * 1e6));
          for (const auto& sample : combined) odometry_output_->motion(sample);
          std::lock_guard<std::mutex> guard(mutex_);
          status_.combined_imu_samples += combined.size();
          if (!combined.empty()) status_.last_combined_imu_ns = combined.back().gyro.acquisition_ns;
          status_.combined_imu_rejected = combiner->rejected(); status_.combined_imu_overflows = combiner->overflows();
        }
        {
          std::lock_guard<std::mutex> guard(mutex_);
          status_.clock_state = clock.recovering() ? "recovering" : "stable";
          status_.clock_discontinuities = clock.discontinuities();
          status_.last_clock_step_ns = clock.last_step_ns();
          status_.clock_recovery_since_ns = clock.recovering() ? clock.since_ns() : 0;
          status_.imu_clock_rejected = held_motion + motion.clock_rejected();
          status_.image_clock_rejected = held_images + pairs.clock_rejected() + stereo.clock_rejected();
        }
        if ((!last_raw && now - started > config_.startup_timeout_s * 1e9) ||
            (last_raw && now - last_raw > config_.stall_timeout_s * 1e9))
          throw std::runtime_error(std::string(last_raw ? "raw_acquisition_stalled" : "first_pair_timeout") +
                                   (products.diagnostic.empty() ? "" : ": " + products.diagnostic.substr(0,1024)));
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    } catch (const std::exception& error) {
      std::lock_guard<std::mutex> guard(mutex_);
      status_.state = "error"; status_.imu_state = config_.enable_imu ? "unavailable" : "disabled";
      status_.detail = error.what();
      RCLCPP_ERROR(node_.get_logger(), "%s", error.what());
    }
    try { provider_->stop(); }
    catch (const std::exception& error) {
      std::lock_guard<std::mutex> guard(mutex_);
      status_.state = "error"; status_.detail += std::string("; cleanup: ") + error.what();
      RCLCPP_ERROR(node_.get_logger(), "cleanup: %s", error.what());
    }
  }

  std::unique_ptr<ZedDetectionBridge> detection_bridge_;
  CameraNode& node_;
  Config config_;
  Identity identity_;
  uint64_t accel_sequence_ = 0, gyro_sequence_ = 0;
  std::unique_ptr<Provider> provider_;
  std::unique_ptr<OdometryOutput> odometry_output_;
  std::atomic<bool> stopping_{false};
  std::thread worker_;
  std::mutex mutex_;
  StatusMessage status_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<TrackingMessage>::SharedPtr tracking_;
  rclcpp::Publisher<FrameMessage>::SharedPtr frames_;
  rclcpp::Publisher<StatusMessage>::SharedPtr status_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr rgb_, depth_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr rgb_info_, depth_info_;
  rclcpp::Publisher<MotionMessage>::SharedPtr accel_, gyro_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr accel_standard_, gyro_standard_;
};

CameraNode::CameraNode(const rclcpp::NodeOptions& options) : CameraNode(options, nullptr) {}
CameraNode::CameraNode(const rclcpp::NodeOptions& options, std::unique_ptr<Provider> provider)
    : Node("rgbd_camera", options), impl_(std::make_unique<Implementation>(*this, std::move(provider))) {}
CameraNode::~CameraNode() = default;
}  // namespace rgbd_camera
RCLCPP_COMPONENTS_REGISTER_NODE(rgbd_camera::CameraNode)
