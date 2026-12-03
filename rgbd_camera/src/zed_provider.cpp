// Copyright (c) 2026 Paul N. Beuchat. MIT License.
#include "rgbd_camera/provider.hpp"
#include "rgbd_camera/device_lock.hpp"
#include "rgbd_camera/zed_detection_sdk.hpp"
#include "zed_uvc.hpp"
#include <sl/Camera.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <mutex>
#include <sstream>
#include <thread>

namespace rgbd_camera {
namespace {
static_assert(ZED_SDK_MAJOR_VERSION==5 && ZED_SDK_MINOR_VERSION==6 && ZED_SDK_PATCH_VERSION==0,
              "The ZED provider requires SDK 5.6.0 headers");
void success(sl::ERROR_CODE rc, const char* operation) {
  // Includes warnings such as CONFIGURATION_FALLBACK and CAMERA_REBOOTING.
  if (rc!=sl::ERROR_CODE::SUCCESS)
    throw std::runtime_error(std::string(operation)+": "+sl::toString(rc).c_str());
}
void sdk_version() {
  if (std::string(sl::Camera::getSDKVersion().c_str())!="5.6.0") throw std::runtime_error("expected ZED SDK 5.6.0");
}
sl::DeviceProperties select_camera(const std::string& serial) {
  std::optional<sl::DeviceProperties> chosen;
  for (const auto& d : sl::Camera::getDeviceList(sl::BUS_TYPE::USB)) {
    if (d.camera_model!=sl::MODEL::ZED2i || !d.serial_number ||
        (!serial.empty() && std::to_string(d.serial_number)!=serial)) continue;
    if (chosen) throw std::runtime_error("ambiguous ZED 2i selection; specify device_id");
    chosen=d;
  }
  if (!chosen) throw std::runtime_error("no matching ZED 2i with SDK serial");
  if (chosen->camera_state!=sl::CAMERA_STATE::AVAILABLE) throw std::runtime_error("requested ZED is unavailable");
  return *chosen;
}
Geometry geometry(const sl::CameraInformation& info, const Config& config, const std::string& factory) {
  const auto& c=info.camera_configuration;
  const auto& calib=c.calibration_parameters;
  const auto& left=calib.left_cam;
  if (c.resolution.width!=1280 || c.resolution.height!=720 || std::abs(c.fps-config.zed_capture_fps)>0.01 ||
      info.camera_model!=sl::MODEL::ZED2i || !(calib.getCameraBaseline()>0))
    throw std::runtime_error("ZED effective stereo mode or calibration mismatch");
  Geometry g;
  g.width=c.resolution.width; g.height=c.resolution.height;
  g.k={left.fx,0,left.cx,0,left.fy,left.cy,0,0,1};
  std::ostringstream settings;
  settings.imbue(std::locale::classic());
  settings << std::hexfloat << "zed-sdk-5.6.0:rectified-left:optical-Z:mm:" << info.serial_number << ':'
    << c.firmware_version << ':' << info.sensors_configuration.firmware_version << ':' << g.width << ':' << g.height
    << ':' << c.fps << ':' << config.zed_depth_mode << ':' << config.zed_depth_device << ':' << sha256(factory);
  for (const auto* eye : {&left,&calib.right_cam}) {
    settings << ':' << eye->fx << ':' << eye->fy << ':' << eye->cx << ':' << eye->cy << ':' << eye->focal_length_metric;
    for (auto v : eye->disto) settings << ':' << v;
  }
  for (auto v : calib.stereo_transform.m) settings << ':' << v;
  for (auto v : info.sensors_configuration.camera_imu_transform.m) settings << ':' << v;
  g.calibration_id=sha256(settings.str());
  g.validate();
  return g;
}
void pack(const sl::Mat& left, const sl::Mat& depth, Frame& out) {
  const auto w=out.geometry.width, h=out.geometry.height;
  if (left.getWidth()!=w || left.getHeight()!=h || depth.getWidth()!=w || depth.getHeight()!=h ||
      left.getDataType()!=sl::MAT_TYPE::U8_C4 || depth.getDataType()!=sl::MAT_TYPE::F32_C1)
    throw std::runtime_error("unexpected ZED left/depth representation");
  out.bgr.resize(size_t(w)*h*3);
  out.depth_le.resize(size_t(w)*h*2);
  const auto* color=left.getPtr<sl::uchar1>();
  const auto* z_map=depth.getPtr<float>();
  for (unsigned y=0;y<h;++y) {
    const auto* bgra=color+y*left.getStepBytes();
    const auto* z=z_map+y*depth.getStep<float>();
    auto* bgr=out.bgr.data()+size_t(y)*w*3;
    auto* mm=out.depth_le.data()+size_t(y)*w*2;
    for (unsigned x=0;x<w;++x) {
      bgr[3*x]=bgra[4*x]; bgr[3*x+1]=bgra[4*x+1]; bgr[3*x+2]=bgra[4*x+2];
      const float v=z[x];
      const uint16_t value=(v>=0.5f && v<=65535.f) ? uint16_t(v+0.5f) : 0;
      mm[2*x]=uint8_t(value); mm[2*x+1]=uint8_t(value>>8);
    }
  }
}

class ZedProvider final : public Provider {
 public:
  ~ZedProvider() override { try { stop(); } catch (...) {} }
  void attach_zed_detection(ZedDetectionBridge* bridge) override { bridge_=bridge; }
  Identity start(const Config& config) override {
    config.validate();
    const char* sdk_home=std::getenv("HOME");
    if (!sdk_home || !*sdk_home) throw std::runtime_error("ZED SDK startup requires HOME in the process environment");
    sdk_version();
    sl::Camera::setTimestampClock(sl::TIMESTAMP_CLOCK::MONOTONIC_CLOCK);
    if (sl::Camera::getTimestampClock()!=sl::TIMESTAMP_CLOCK::MONOTONIC_CLOCK) throw std::runtime_error("ZED clock must be Linux monotonic");
    // An active SDK session may disappear from discovery. Claim a named device
    // before probing so an incumbent Lucid owner reports a useful busy error.
    if (!config.device_id.empty()) lock_.acquire("zed:"+config.device_id);
    const auto device=select_camera(config.device_id);
    const auto serial=std::to_string(device.serial_number);
    Identity id;
    id.backend="zed-sdk-5.6.0";
    id.source_id="zed:"+serial;
    if (config.device_id.empty()) lock_.acquire(id.source_id);
    sensor_.prepare(serial);
    const auto env=std::getenv("ZED_DIR");
    const auto settings=config.zed_settings_path.empty() ?
        std::filesystem::path(env ? env : "/usr/local/zed")/"settings" : std::filesystem::path(config.zed_settings_path);
    std::ifstream file(settings/("SN"+serial+".conf"), std::ios::binary);
    std::string factory{std::istreambuf_iterator<char>(file),{}};
    if (factory.empty()) throw std::runtime_error("selected ZED factory calibration must be staged before open");
    sl::InitParameters init;
    init.input.setFromSerialNumber(device.serial_number);
    init.optional_settings_path=settings.c_str(); init.camera_resolution=sl::RESOLUTION::HD720;
    init.camera_fps=config.zed_capture_fps; init.grab_compute_capping_fps=config.zed_capture_fps>30 ? 30 : 0;
    init.depth_mode=config.zed_depth_mode=="NEURAL" ? sl::DEPTH_MODE::NEURAL : sl::DEPTH_MODE::NEURAL_LIGHT;
    init.depth_compute_device=config.zed_depth_device=="GPU" ? sl::DEPTH_COMPUTE_DEVICE::GPU : sl::DEPTH_COMPUTE_DEVICE::PVA;
    init.depth_stabilization=0; init.coordinate_units=sl::UNIT::MILLIMETER; init.coordinate_system=sl::COORDINATE_SYSTEM::IMAGE;
    init.sensors_required=true; init.async_grab_camera_recovery=true; init.open_timeout_sec=5;
    metadata_=std::make_unique<ZedMetadata>();
    metadata_->open(device.path.c_str(), config.zed_video_usb_serial, config.zed_video_usb_port);
    camera_=std::make_unique<sl::Camera>();
    success(camera_->open(init),"ZED open");
    const auto effective=camera_->getInitParameters();
    if (effective.depth_compute_device!=init.depth_compute_device || effective.depth_mode!=init.depth_mode ||
        effective.depth_stabilization!=0 || effective.coordinate_units!=init.coordinate_units ||
        effective.coordinate_system!=init.coordinate_system)
      throw std::runtime_error("ZED effective depth configuration mismatch");
    const auto info=camera_->getCameraInformation();
    if (info.serial_number!=device.serial_number) throw std::runtime_error("ZED opened unexpected camera");
    geometry_=geometry(info,config,factory);
    if (config.zed_odometry_mode != "off") {
      if (bridge_) throw std::runtime_error("GEN_3 odometry and SDK object tracking cannot share this profile");
      sl::PositionalTrackingParameters params;
      params.mode=sl::POSITIONAL_TRACKING_MODE::GEN_3;
      params.compute_preference=sl::COMPUTE_PREFERENCE::AUTO;
      params.enable_imu_fusion=config.zed_odometry_mode=="vio";
      params.enable_area_memory=false;
      params.enable_pose_smoothing=false;
      params.set_floor_as_origin=false;
      params.set_gravity_as_origin=false;
      success(camera_->enablePositionalTracking(params),"enable ZED GEN_3");
      tracking_enabled_=true;
      const auto actual=camera_->getPositionalTrackingParameters();
      if (!camera_->isPositionalTrackingEnabled() || actual.mode!=params.mode ||
          actual.enable_imu_fusion!=params.enable_imu_fusion || actual.enable_area_memory ||
          !actual.area_file_path.empty() || actual.enable_pose_smoothing || actual.set_as_static ||
          actual.set_floor_as_origin || actual.set_gravity_as_origin || actual.compute_preference!=params.compute_preference)
        throw std::runtime_error("ZED effective positional tracking configuration mismatch");
    }
    if (bridge_) detection_=std::make_unique<ZedDetection>(*camera_,*bridge_);
    id.usb_speed=metadata_->speed+" Mb/s";
    id.clock_domain="linux_monotonic:"+read_identifier("/proc/sys/kernel/random/boot_id");
    id.generation=read_identifier("/proc/sys/kernel/random/uuid");
    id.unix_offset_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count()-monotonic_ns();
    worker_=std::thread([this,rate=config.zed_capture_fps] { acquire(rate); });
    return id;
  }
  Products poll() override {
    std::lock_guard<std::mutex> guard(mutex_);
    if (fault_) std::rethrow_exception(fault_);
    if (delivered_) { delivered_=false; cv_.notify_one(); }
    Products out;
    out.frame=std::move(pending_);
    if (bridge_ && out.frame) delivered_=true;
    out.diagnostic=diagnostic_;
    return out;
  }
  void process_zed_detection(const ZedDetectionFrame& frame) override {
    // The SDK grab worker is waiting for the *next* poll to release this grab.
    detection_->process(frame);
  }
  void stop() override {
    { std::lock_guard<std::mutex> guard(mutex_); stopping_=true; }
    cv_.notify_one();
    if (worker_.joinable()) worker_.join();
    detection_.reset();
    // The SDK may acquire USB resources before open() throws. Its destructor
    // closes even a partial session before we restore the kernel driver.
    if (tracking_enabled_) {
      camera_->disablePositionalTracking();
      tracking_enabled_=false;
    }
    camera_.reset();
    metadata_.reset();
    try {
      sensor_.restore();
    } catch (...) {
      lock_.close();
      throw;
    }
    lock_.close();
  }
 private:
  ZedTracking tracking(int64_t image_ns) {
    sl::Pose pose;
    const auto state=camera_->getPosition(pose,sl::REFERENCE_FRAME::WORLD);
    const auto detail=camera_->getPositionalTrackingStatus();
    ZedTracking sample;
    sample.image_ns=image_ns;
    sample.pose_ns=pose.timestamp.getNanoseconds();
    sample.pose_state=sl::toString(state).c_str();
    sample.odometry_state=sl::toString(detail.odometry_status).c_str();
    sample.fusion_state=sl::toString(detail.tracking_fusion_status).c_str();
    if (!pose.valid || state!=sl::POSITIONAL_TRACKING_STATE::OK || sample.pose_ns!=image_ns) return sample;
    const auto t=pose.pose_data.getTranslation();
    const auto q=pose.pose_data.getOrientation();
    const double norm=std::sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w);
    if (!std::isfinite(t.x) || !std::isfinite(t.y) || !std::isfinite(t.z) ||
        !std::isfinite(norm) || std::abs(norm-1.)>0.005) return sample;
    sample.translation_m={t.x*0.001,t.y*0.001,t.z*0.001};
    sample.orientation_xyzw={q.x/norm,q.y/norm,q.z/norm,q.w/norm};
    sample.valid=true;
    return sample;
  }

  void acquire(int rate) {
    try {
      sl::Mat left, depth;
      ZedCounter counter;
      uint64_t unmatched=0, overwritten=0, wraps=0;
      int64_t max_sdk_uvc_delta_ns=0;
      std::optional<uint32_t> last_pts;
      sl::RuntimeParameters rt;
      rt.enable_fill_mode=false;
      rt.measure3D_reference_frame=sl::REFERENCE_FRAME::CAMERA;
      while (true) {
        {
          std::unique_lock<std::mutex> lock(mutex_);
          cv_.wait(lock,[&] {return stopping_ || !bridge_ || (!pending_ && !delivered_);});
          if (stopping_) return;
        }
        success(camera_->grab(rt),"ZED grab");
        const auto received=monotonic_ns();
        const auto sdk_ns=int64_t(camera_->getTimestamp(sl::TIME_REFERENCE::IMAGE).getNanoseconds());
        auto event=metadata_->match(sdk_ns);
        if (!event) {
          std::lock_guard<std::mutex> lock(mutex_);
          diagnostic_="ZED unmatched_metadata="+std::to_string(++unmatched);
          continue;
        }
        const auto stamp=counter.advance(*event,rate);
        max_sdk_uvc_delta_ns=std::max(max_sdk_uvc_delta_ns,std::abs(sdk_ns-event->kernel_ns));
        if (last_pts && event->pts<*last_pts) ++wraps;
        last_pts=event->pts;
        success(camera_->retrieveImage(left,sl::VIEW::LEFT),"ZED retrieve rectified left");
        success(camera_->retrieveMeasure(depth,sl::MEASURE::DEPTH),"ZED retrieve optical Z");
        auto frame=std::make_unique<Frame>();
        frame->sequence=frame->depth_sequence=stamp.sequence;
        frame->acquisition_ns=frame->depth_acquisition_ns=event->kernel_ns;
        frame->received_ns=received;
        frame->clocks.fill({stamp.device_ns,sdk_ns});
        if (tracking_enabled_) frame->tracking=tracking(sdk_ns);
        frame->geometry=geometry_;
        pack(left,depth,*frame);
        std::lock_guard<std::mutex> lock(mutex_);
        if (pending_) ++overwritten;
        pending_=std::move(frame);
        diagnostic_="zed_native_hz="+std::to_string(rate)+" compute_cap_hz=30 unmatched_metadata="+
            std::to_string(unmatched)+" overwritten="+std::to_string(overwritten)+
            " max_sdk_uvc_delta_ns="+std::to_string(max_sdk_uvc_delta_ns)+
            " sdk_dropped="+std::to_string(camera_->getFrameDroppedCount())+
            " native_observed_without_grab="+std::to_string(metadata_->matched_intervals_without_grab())+
            " native_missing_metadata="+std::to_string(metadata_->missing_metadata_intervals())+
            " pts_wraps="+std::to_string(wraps)+" cadence_disagreements="+std::to_string(counter.cadence_disagreements());
      }
    } catch (...) { std::lock_guard<std::mutex> lock(mutex_); fault_=std::current_exception(); }
  }
  DeviceLock lock_;
  ZedSensorBinding sensor_;
  std::unique_ptr<sl::Camera> camera_;
  std::unique_ptr<ZedMetadata> metadata_;
  Geometry geometry_;
  bool tracking_enabled_=false;
  ZedDetectionBridge* bridge_=nullptr;
  std::unique_ptr<ZedDetection> detection_;
  std::mutex mutex_;
  std::condition_variable cv_;
  std::thread worker_;
  bool stopping_=false, delivered_=false;
  std::unique_ptr<Frame> pending_;
  std::exception_ptr fault_;
  std::string diagnostic_;
};
}
std::vector<DeviceDescriptor> discover_zed() {
  sdk_version();
  std::vector<DeviceDescriptor> result;
  for (const auto& d : sl::Camera::getDeviceList(sl::BUS_TYPE::USB)) if (d.camera_model==sl::MODEL::ZED2i && d.serial_number)
    result.push_back({std::to_string(d.serial_number),sl::toString(d.camera_state).c_str(),"USB"});
  return result;
}
std::unique_ptr<Provider> make_zed_provider() { return std::make_unique<ZedProvider>(); }
}
