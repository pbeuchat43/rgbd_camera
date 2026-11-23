// Copyright (c) 2026 Paul N. Beuchat. MIT License.
#include "../src/zed_uvc.hpp"
#include "rgbd_camera/camera_node.hpp"
#include <rgbd_camera_interfaces/msg/frame.hpp>
#include <rgbd_camera_interfaces/msg/status.hpp>
#include <atomic>
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <thread>

using namespace rgbd_camera;
using namespace std::chrono_literals;

namespace {
constexpr int64_t period_ns = 1000000000 / 30;
constexpr int64_t clock_step_ns = 10000000;
constexpr uint32_t isolated_offset = 4;
constexpr uint32_t persistent_offset = 16;

void check(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

void check_match_limits() {
  ZedEventJoin outside_tolerance;
  outside_tolerance.push({1, 0, 1001001});
  check(!outside_tolerance.match(1000000), "accepted a record outside the join tolerance");

  ZedEventJoin inside_tolerance;
  inside_tolerance.push({1, 0, 1001000});
  check(inside_tolerance.match(1000000).has_value(), "rejected a unique record on the tolerance boundary");

  ZedEventJoin ambiguous;
  ambiguous.push({1, 0, 999000});
  ambiguous.push({2, 0, 1001000});
  check(!ambiguous.match(1000000), "accepted an ambiguous metadata match");
}

// Supply deterministic 30 Hz metadata and change only the simulated SDK clock.
class OffsetFixture final : public Provider {
 public:
  OffsetFixture(bool inject_offsets, std::atomic<bool>& stopped)
      : inject_offsets_(inject_offsets), stopped_(stopped) {}

  Identity start(const Config&) override {
    Identity id;
    id.source_id = "synthetic:zed";
    id.generation = read_identifier("/proc/sys/kernel/random/uuid");
    id.clock_domain = "synthetic:monotonic";
    id.unix_offset_ns = 1700000000000000000LL;
    return id;
  }

  Products poll() override {
    Products products;
    products.diagnostic = diagnostic_;
    const auto now = monotonic_ns();
    if (!start_ns_) start_ns_ = now;
    const auto kernel_ns = start_ns_ + (sequence_ + 1) * period_ns;
    if (now < kernel_ns) return products;

    ++sequence_;
    join_.push({sequence_, sequence_ * 5000000u, kernel_ns});
    auto sdk_ns = kernel_ns;
    if (inject_offsets_ && sequence_ == isolated_offset) sdk_ns -= clock_step_ns;
    if (inject_offsets_ && sequence_ >= persistent_offset) sdk_ns += clock_step_ns;
    const auto event = join_.match(sdk_ns);
    if (!event) {
      diagnostic_ = "ZED unmatched_metadata=" + std::to_string(++unmatched_);
      products.diagnostic = diagnostic_;
      return products;
    }

    const auto stamp = counter_.advance(*event, 30);
    products.frame = std::make_unique<Frame>();
    auto& frame = *products.frame;
    frame.sequence = frame.depth_sequence = stamp.sequence;
    frame.acquisition_ns = frame.depth_acquisition_ns = event->kernel_ns;
    frame.received_ns = now;
    frame.clocks.fill({stamp.device_ns, sdk_ns});
    frame.geometry.width = 1280;
    frame.geometry.height = 720;
    frame.geometry.k = {500, 0, 640, 0, 500, 360, 0, 0, 1};
    frame.geometry.calibration_id = "synthetic";
    frame.bgr.resize(1280 * 720 * 3);
    frame.depth_le.resize(1280 * 720 * 2);
    return products;
  }

  void stop() override { stopped_ = true; }

 private:
  bool inject_offsets_;
  std::atomic<bool>& stopped_;
  ZedEventJoin join_;
  ZedCounter counter_;
  std::string diagnostic_;
  int64_t start_ns_ = 0;
  uint32_t sequence_ = 0, unmatched_ = 0;
};

std::string run_session(bool inject_offsets) {
  auto observer = std::make_shared<rclcpp::Node>("zed_offset_observer",
      rclcpp::NodeOptions().use_intra_process_comms(true));
  bool original_frames = false, continued_frames = false, terminal = false;
  std::string generation;
  auto frame_sub = observer->create_subscription<rgbd_camera_interfaces::msg::Frame>(
      "/rgbd_camera/frames", rclcpp::SensorDataQoS(),
      [&](rgbd_camera_interfaces::msg::Frame::ConstSharedPtr frame) {
        if (generation.empty()) generation = frame->capture.generation;
        check(frame->capture.generation == generation, "timing generation changed within session");
        const auto seq = frame->capture.sequence;
        if (inject_offsets) {
          check(seq != isolated_offset && seq < persistent_offset, "unmatched grab published");
          original_frames |= seq < isolated_offset;
          continued_frames |= seq > isolated_offset;
        }
      });
  auto status_sub = observer->create_subscription<rgbd_camera_interfaces::msg::Status>(
      "/rgbd_camera/status", rclcpp::SensorDataQoS(),
      [&](rgbd_camera_interfaces::msg::Status::ConstSharedPtr status) {
        check(status->timestamp_policy == "recover" && status->clock_discontinuities == 0 &&
              status->clock_state == "stable", "unmatched grab entered mapped-clock recovery");
        if (status->state != "error") return;
        check(inject_offsets && status->detail.find("raw_acquisition_stalled: ZED unmatched_metadata=") == 0,
              "unexpected acquisition error");
        check(status->frames == persistent_offset - 2 && status->sequence_gaps == 1 &&
              status->generation == generation, "unexpected admissions before the stall");
        terminal = true;
      });

  std::atomic<bool> stopped{false};
  auto options = rclcpp::NodeOptions().use_intra_process_comms(true).parameter_overrides({
      {"backend", std::string{"zed"}}, {"width", 1280}, {"height", 720}, {"fps", 30.0}, {"stall_timeout_s", 1.0}});
  auto camera = std::make_shared<CameraNode>(options, std::make_unique<OffsetFixture>(inject_offsets, stopped));
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(observer);
  executor.add_node(camera);
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    if (inject_offsets ? terminal && stopped.load() : !generation.empty()) break;
    std::this_thread::sleep_for(1ms);
  }
  if (inject_offsets)
    check(original_frames && continued_frames && terminal && stopped.load(), "missing continuation or terminal stop");
  check(!generation.empty(), "camera delivered no matched frames");
  return generation;
}
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    check_match_limits();
    const auto original = run_session(true);
    const auto restarted = run_session(false);
    check(original != restarted, "explicit restart reused the previous generation");
    rclcpp::shutdown();
    std::cout << "ZED metadata offset, stall and restart checks passed with a synthetic provider\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
}
