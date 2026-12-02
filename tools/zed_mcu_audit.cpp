// Copyright (c) 2026 Paul N. Beuchat. MIT License.
// Optional test-only link input for zed_timing_probe on little-endian Jetson.
// Observe completions from the SDK's own 2b03:f881 interrupt IN transfer.
// Packet layout: Stereolabs zed-open-capture, include/sensorcapture_def.hpp.
#include <libusb-1.0/libusb.h>
#include <dlfcn.h>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <mutex>

namespace {
std::mutex callback_lock;
std::map<libusb_transfer*, libusb_transfer_cb_fn> callbacks;

bool sensor_read(libusb_transfer* transfer) {
    if (!transfer || !transfer->callback || transfer->type != LIBUSB_TRANSFER_TYPE_INTERRUPT ||
        !(transfer->endpoint & LIBUSB_ENDPOINT_IN)) return false;
    libusb_device_descriptor device{};
    return libusb_get_device_descriptor(libusb_get_device(transfer->dev_handle), &device) == 0 &&
           device.idVendor == 0x2b03 && device.idProduct == 0xf881;
}

void record_report(const libusb_transfer& transfer) {
    const auto* bytes = transfer.buffer;
    if (transfer.status != LIBUSB_TRANSFER_COMPLETED || transfer.actual_length < 28 ||
        bytes == nullptr || bytes[0] != 1) return;
    static FILE* file = [] {
        auto* stream = std::fopen("mcu-reports.csv", "wx");
        if (stream) std::fputs("host_ns,invalid,tick,gx,gy,gz,ax,ay,az,frame_sync,frame_sync_count\n", stream);
        return stream;
    }();
    if (!file) return;
    uint64_t tick;
    uint32_t sync_count;
    int16_t axes[6];
    std::memcpy(&tick, bytes + 2, sizeof(tick));
    std::memcpy(axes, bytes + 10, sizeof(axes));
    std::memcpy(&sync_count, bytes + 24, sizeof(sync_count));
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    std::fprintf(file, "%lld,%u,%llu,%d,%d,%d,%d,%d,%d,%u,%u\n", static_cast<long long>(ns),
                 bytes[1], static_cast<unsigned long long>(tick), axes[0], axes[1], axes[2],
                 axes[3], axes[4], axes[5], bytes[22], sync_count);
}

void sensor_completion(libusb_transfer* transfer) {
    libusb_transfer_cb_fn original;
    {
        const std::lock_guard<std::mutex> guard(callback_lock);
        original = callbacks.at(transfer);
        callbacks.erase(transfer);
        transfer->callback = original;
        record_report(*transfer);
    }
    original(transfer);
}
}  // namespace

// Link this symbol into the diagnostic executable only. Restore the SDK's callback
// on submission failure and before invoking it, including when it resubmits.
extern "C" int libusb_submit_transfer(libusb_transfer* transfer) {
    static auto submit = reinterpret_cast<decltype(&libusb_submit_transfer)>(dlsym(RTLD_NEXT, "libusb_submit_transfer"));
    if (!submit) std::abort();
    if (!sensor_read(transfer)) return submit(transfer);
    const std::lock_guard<std::mutex> guard(callback_lock);
    if (callbacks.count(transfer)) return submit(transfer);
    callbacks.emplace(transfer, transfer->callback);
    transfer->callback = sensor_completion;
    const int result = submit(transfer);
    if (result) {
        transfer->callback = callbacks.at(transfer);
        callbacks.erase(transfer);
    }
    return result;
}
