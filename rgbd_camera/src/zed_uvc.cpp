// Copyright (c) 2026 Paul N. Beuchat. MIT License.
#include "zed_uvc.hpp"
#include <linux/usbdevice_fs.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <fcntl.h>
#include <unistd.h>
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <sstream>
#include <stdexcept>
#include <system_error>

namespace rgbd_camera {
namespace fs = std::filesystem;
namespace {
void sysfail(const char* operation) { throw std::system_error(errno, std::generic_category(), operation); }
int call(int fd, unsigned long request, void* arg) {
  int rc;
  do { rc = ::ioctl(fd, request, arg); } while (rc < 0 && errno == EINTR);
  return rc;
}
std::string value(const fs::path& path) {
  std::ifstream in(path);
  std::string result;
  std::getline(in, result);
  return result;
}
uint32_t le32(const uint8_t* p) {
  return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}
bool supports_clock(const fs::path& usb) {
  std::ifstream in(usb/"descriptors", std::ios::binary);
  std::vector<uint8_t> bytes{std::istreambuf_iterator<char>(in), {}};
  bool video_control = false;
  for (size_t i=0; i+2<=bytes.size();) {
    size_t length=bytes[i];
    if (length<2 || length>bytes.size()-i) return false;
    if (bytes[i+1]==4 && length>=9) video_control=bytes[i+5]==14 && bytes[i+6]==1;
    if (video_control && bytes[i+1]==0x24 && length>=12 && bytes[i+2]==1)
      return le32(bytes.data()+i+7)==150000000;
    i+=length;
  }
  return false;
}
std::optional<uint32_t> pts(const uint8_t* p, size_t size) {
  std::optional<uint32_t> stamp;
  for (size_t i=0; i<size;) {
    if (size-i<12) return {};
    const size_t len=p[i+10];
    const auto flags=p[i+11];
    if (len<2 || len>size-i-10 || (flags & 0x40)) return {};
    if (flags & 4) {
      if (len<6) return {};
      const auto current=le32(p+i+12);
      if (stamp && *stamp!=current) return {};
      stamp=current;
    }
    i+=10+len;
  }
  return stamp;
}
}

void ZedSensorBinding::prepare(const std::string& serial) {
  for (const auto& entry : fs::directory_iterator("/sys/bus/usb/devices")) {
    const auto& p=entry.path();
    if (value(p/"idVendor")!="2b03" || value(p/"idProduct")!="f881" || value(p/"serial")!=serial) continue;
    if (fd_>=0) throw std::runtime_error("ambiguous ZED sensor controller identity");
    std::ostringstream name;
    name << "/dev/bus/usb/" << std::setfill('0') << std::setw(3) << std::stoi(value(p/"busnum"))
         << '/' << std::setw(3) << std::stoi(value(p/"devnum"));
    fd_=::open(name.str().c_str(), O_RDWR|O_CLOEXEC);
    if (fd_<0) sysfail("open serial-selected ZED sensor USB controller");
    const auto driver=p/(p.filename().string()+":1.0")/"driver";
    bound_=fs::exists(driver) && fs::canonical(driver).filename()=="usbhid";
  }
  if (fd_<0) throw std::runtime_error("missing matching ZED sensor controller");
}
void ZedSensorBinding::restore() {
  if (fd_<0) return;
  bool failed=false;
  if (bound_) {
    usbdevfs_ioctl request{};
    request.ifno=0;
    request.ioctl_code=USBDEVFS_CONNECT;
    usbdevfs_getdriver current{};
    int state=call(fd_,USBDEVFS_GETDRIVER,&current);
    if (state<0 && errno==ENODATA) {
      state=call(fd_,USBDEVFS_IOCTL,&request);
      if (state>=0) state=call(fd_,USBDEVFS_GETDRIVER,&current);
    }
    failed=state<0 ? errno!=ENODEV : std::string(current.driver)!="usbhid";
  }
  ::close(fd_); fd_=-1;
  if (failed) throw std::runtime_error("unable to restore original ZED sensor usbhid binding");
}
ZedSensorBinding::~ZedSensorBinding() { try { restore(); } catch (...) {} }

void ZedMetadata::open(const std::string& video_node, const std::string& usb_serial, const std::string& usb_port) {
  const auto video=fs::canonical(video_node);
  if (video.parent_path()!="/dev" || video.filename().string().find("video")!=0)
    throw std::runtime_error("SDK did not identify a V4L2 video node");
  const fs::path root="/sys/class/video4linux";
  const auto interface=fs::canonical(root/video.filename()/"device");
  const auto usb=interface.parent_path();
  if (!usb_port.empty() && usb.filename()!=usb_port) throw std::runtime_error("selected ZED video USB port mismatch");
  if (!usb_serial.empty() && value(usb/"serial")!=usb_serial) throw std::runtime_error("selected ZED video USB serial mismatch");
  speed=value(usb/"speed");
  if (value(usb/"idVendor")!="2b03" || value(usb/"idProduct")!="f880" || std::stoi(speed)<5000 || !supports_clock(usb))
    throw std::runtime_error("incompatible ZED USB link, model or UVC clock");
  for (const auto& entry : fs::directory_iterator(root)) {
    if (entry.path().filename()==video.filename() || fs::canonical(entry.path()/"device")!=interface) continue;
    auto path=fs::path("/dev")/entry.path().filename();
    const int fd=::open(path.c_str(), O_RDWR|O_NONBLOCK|O_CLOEXEC);
    if (fd<0) sysfail("open ZED metadata sibling");
    v4l2_capability cap{}; v4l2_format fmt{}; fmt.type=V4L2_BUF_TYPE_META_CAPTURE;
    if (call(fd,VIDIOC_QUERYCAP,&cap)<0 || !(cap.device_caps & V4L2_CAP_META_CAPTURE) ||
        call(fd,VIDIOC_G_FMT,&fmt)<0 || fmt.fmt.meta.dataformat!=V4L2_META_FMT_UVC) { ::close(fd); continue; }
    if (fd_>=0) { ::close(fd); throw std::runtime_error("ambiguous ZED UVC metadata endpoint"); }
    fd_=fd;
  }
  if (fd_<0) throw std::runtime_error("missing ZED UVC metadata endpoint");
  v4l2_requestbuffers req{}; req.type=V4L2_BUF_TYPE_META_CAPTURE; req.memory=V4L2_MEMORY_MMAP; req.count=16;
  if (call(fd_,VIDIOC_REQBUFS,&req)<0) sysfail("request ZED metadata buffers");
  for (unsigned i=0; i<req.count; ++i) {
    v4l2_buffer b{}; b.type=req.type; b.memory=req.memory; b.index=i;
    if (call(fd_,VIDIOC_QUERYBUF,&b)<0) sysfail("query ZED metadata buffer");
    auto* map=mmap(nullptr,b.length,PROT_READ|PROT_WRITE,MAP_SHARED,fd_,b.m.offset);
    if (map==MAP_FAILED) sysfail("map ZED metadata buffer");
    maps_.push_back({map,b.length});
    if (call(fd_,VIDIOC_QBUF,&b)<0) sysfail("enqueue ZED metadata");
  }
  if (call(fd_,VIDIOC_STREAMON,&req.type)<0) sysfail("start ZED metadata capture");
}
ZedMetadata::~ZedMetadata() {
  if (fd_>=0) { auto type=V4L2_BUF_TYPE_META_CAPTURE; call(fd_,VIDIOC_STREAMOFF,&type); }
  for (const auto& map : maps_) munmap(map.address,map.size);
  if (fd_>=0) ::close(fd_);
}
void ZedMetadata::drain() {
  for (size_t i=0; i<maps_.size(); ++i) {
    v4l2_buffer b{}; b.type=V4L2_BUF_TYPE_META_CAPTURE; b.memory=V4L2_MEMORY_MMAP;
    if (call(fd_,VIDIOC_DQBUF,&b)<0) {
      if (errno==EAGAIN) return;
      sysfail("dequeue ZED metadata");
    }
    const auto& map=maps_.at(b.index);
    const bool usable=(b.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK)==V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC &&
      (b.flags & V4L2_BUF_FLAG_TSTAMP_SRC_MASK)==V4L2_BUF_FLAG_TSTAMP_SRC_SOE &&
      !(b.flags & V4L2_BUF_FLAG_ERROR) && b.bytesused<=map.size;
    if (usable) {
      const auto tick=pts(static_cast<const uint8_t*>(map.address),b.bytesused);
      if (tick) {
        join_.push({b.sequence,*tick,b.timestamp.tv_sec*1000000000LL+b.timestamp.tv_usec*1000LL});
      }
    }
    if (call(fd_,VIDIOC_QBUF,&b)<0) sysfail("requeue ZED metadata");
  }
}
std::optional<ZedEvent> ZedMetadata::match(int64_t sdk_ns) {
  drain();
  return join_.match(sdk_ns);
}
void ZedEventJoin::push(const ZedEvent& event) {
  if (events_.size()==64) events_.pop_front();
  events_.push_back(event);
}
std::optional<ZedEvent> ZedEventJoin::match(int64_t sdk_ns) {
  std::optional<ZedEvent> result;
  unsigned matches=0;
  uint32_t intervening=0;
  for (auto it=events_.begin(); it!=events_.end(); ++it) {
    if (last_match_ && it->kernel_ns>last_match_->kernel_ns && it->kernel_ns<sdk_ns-1000) ++intervening;
    if (std::abs(it->kernel_ns-sdk_ns)<=1000) { ++matches; result=*it; }
  }
  if (matches!=1) return {};
  if (last_match_) {
    const auto delta=uint32_t(result->sequence-last_match_->sequence);
    if (delta && delta<0x80000000u) {
      const auto accounted=std::min(intervening,delta-1);
      unprocessed_+=accounted;
      missing_+=delta-1-accounted;
    }
  }
  events_.erase(std::remove_if(events_.begin(),events_.end(),[&](const auto& e) { return e.kernel_ns<=sdk_ns+1000; }),events_.end());
  last_match_=result;
  return result;
}
ZedStamp ZedCounter::advance(const ZedEvent& e, int native_fps) {
  if (!previous_) { sequence_=e.sequence; ticks_=e.pts; }
  else {
    const auto ds=uint32_t(e.sequence-previous_->sequence), dt=uint32_t(e.pts-previous_->pts);
    // The kernel can advance its sequence by three over two native periods.
    // Preserve that sequence. If it disagrees with PTS cadence, corroborate
    // the raw tick interval with the independent kernel timestamp before use.
    const double periods=double(dt)*native_fps/150000000.0;
    const auto physical_intervals=std::llround(periods);
    const auto kernel_delta=e.kernel_ns-previous_->kernel_ns;
    const auto raw_delta_ns=int64_t(uint64_t(dt)*20/3);
    const bool agrees=physical_intervals==int64_t(ds);
    if (!ds || ds>uint32_t(14*native_fps) || physical_intervals<1 || physical_intervals>14*native_fps ||
        std::abs(periods-physical_intervals)>0.1 ||
        (!agrees && std::abs(raw_delta_ns-kernel_delta)>1000000000LL/(4*native_fps)))
      throw std::runtime_error("ZED UVC counter reset or ambiguous gap; restart the session: seq="+
        std::to_string(previous_->sequence)+"->"+std::to_string(e.sequence)+" pts="+
        std::to_string(previous_->pts)+"->"+std::to_string(e.pts)+" kernel_delta_ns="+
        std::to_string(e.kernel_ns-previous_->kernel_ns));
    if (!agrees) ++cadence_disagreements_;
    sequence_+=ds; ticks_+=dt;
  }
  previous_=e;
  return {sequence_,int64_t(ticks_/3*20+(ticks_%3)*20/3)};
}
}
