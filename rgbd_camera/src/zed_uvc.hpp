// Copyright (c) 2026 Paul N. Beuchat. MIT License.
#pragma once
#include <cstdint>
#include <deque>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace rgbd_camera {
struct ZedEvent {
  uint32_t sequence, pts;
  int64_t kernel_ns;
};

// Keep capture association independent of the V4L2 transport.
class ZedEventJoin {
 public:
  void push(const ZedEvent& event);
  std::optional<ZedEvent> match(int64_t sdk_ns);
  uint64_t matched_intervals_without_grab() const { return unprocessed_; }
  uint64_t missing_metadata_intervals() const { return missing_; }
 private:
  std::deque<ZedEvent> events_;
  std::optional<ZedEvent> last_match_;
  uint64_t unprocessed_=0, missing_=0;
};

// Capture only the metadata sibling of the selected SDK video node.
class ZedMetadata {
 public:
  ZedMetadata() = default;
  ~ZedMetadata();
  ZedMetadata(const ZedMetadata&) = delete;
  ZedMetadata& operator=(const ZedMetadata&) = delete;
  void open(const std::string& video_node, const std::string& usb_serial, const std::string& usb_port);
  std::optional<ZedEvent> match(int64_t sdk_ns);
  std::string speed;
  uint64_t matched_intervals_without_grab() const { return join_.matched_intervals_without_grab(); }
  uint64_t missing_metadata_intervals() const { return join_.missing_metadata_intervals(); }
 private:
  void drain();
  struct Map { void* address; size_t size; };
  int fd_ = -1;
  std::vector<Map> maps_;
  ZedEventJoin join_;
};

struct ZedStamp { uint64_t sequence; int64_t device_ns; };
class ZedCounter {
 public:
  ZedStamp advance(const ZedEvent& event, int native_fps);
  uint64_t cadence_disagreements() const { return cadence_disagreements_; }
 private:
  std::optional<ZedEvent> previous_;
  uint64_t sequence_ = 0, ticks_ = 0, cadence_disagreements_ = 0;
};

// SDK 5.6 can leave interface 0 detached from usbhid. Retain the USB fd
// of this serial so replug or enumeration changes cannot redirect cleanup.
class ZedSensorBinding {
 public:
  ~ZedSensorBinding();
  void prepare(const std::string& serial);
  void restore();
 private:
  int fd_ = -1;
  bool bound_ = false;
};
}
