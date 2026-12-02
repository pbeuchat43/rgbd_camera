// Copyright (c) 2026 Paul N. Beuchat. MIT License.
// Private bench recorder. SDK IMAGE is an event key, never an eye midpoint.
#include "zed_uvc.hpp"
#include "rgbd_camera/device_lock.hpp"
#include <sl/Camera.hpp>
#include <zlib.h>
#include <sys/stat.h>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace fs = std::filesystem;
using sl::ERROR_CODE;

static void check(ERROR_CODE result, const char* operation) {
    if (result != ERROR_CODE::SUCCESS)
        throw std::runtime_error(std::string(operation) + ": " + sl::toString(result).c_str());
}

static int64_t host_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

static std::string first_line(const fs::path& path) {
    std::ifstream in(path);
    std::string value;
    if (!std::getline(in, value)) throw std::runtime_error("Cannot read " + path.string());
    return value;
}

static std::ofstream ledger(const fs::path& path) {
    std::ofstream file;
    file.exceptions(std::ios::badbit | std::ios::failbit);
    file.open(path);
    file << std::setprecision(10);
    return file;
}

struct Eye {
    uint32_t crc;
    double mean;
};

static size_t imu_batch(sl::Camera& camera, int grab_index, std::ostream& out) {
    std::vector<sl::SensorsData> batch;
    check(camera.getSensorsDataBatch(batch), "read full IMU batch");
    for (size_t j = 0; j < batch.size(); ++j) {
        const auto& s = batch[j].imu;
        if (!s.is_available) throw std::runtime_error("Unavailable IMU in batch");
        out << grab_index << ',' << j << ',' << s.timestamp.getNanoseconds() << ',' << s.angular_velocity.x << ','
            << s.angular_velocity.y << ',' << s.angular_velocity.z << ',' << s.linear_acceleration.x << ','
            << s.linear_acceleration.y << ',' << s.linear_acceleration.z << ','
            << s.angular_velocity_uncalibrated.x << ',' << s.angular_velocity_uncalibrated.y << ','
            << s.angular_velocity_uncalibrated.z << ',' << s.linear_acceleration_uncalibrated.x << ','
            << s.linear_acceleration_uncalibrated.y << ',' << s.linear_acceleration_uncalibrated.z << '\n';
    }
    return batch.size();
}

static std::ofstream imu_ledger(const fs::path& dir) {
    auto stream = ledger(dir / "imu.csv");
    stream << "grab_index,batch_index,imu_ns,gx_deg_s,gy_deg_s,gz_deg_s,ax_m_s2,ay_m_s2,az_m_s2,"
              "uncal_gx,uncal_gy,uncal_gz,uncal_ax,uncal_ay,uncal_az\n";
    return stream;
}

static void save_rectified(sl::Camera& camera, sl::VIEW view, const fs::path& path) {
    sl::Mat eye;
    check(camera.retrieveImage(eye, view), "retrieve rectified mono view");
    auto out = ledger(path);
    out << "P5\n" << eye.getWidth() << ' ' << eye.getHeight() << "\n255\n";
    for (size_t y = 0; y < eye.getHeight(); ++y)
        out.write(reinterpret_cast<const char*>(eye.getPtr<sl::uchar1>() + y * eye.getStepBytes()), eye.getWidth());
}

static Eye read_eye(sl::Camera& camera, sl::Mat& image, sl::VIEW view) {
    check(camera.retrieveImage(image, view), "retrieve original mono view");
    if (image.getWidth() != 1280 || image.getHeight() != 720 || image.getDataType() != sl::MAT_TYPE::U8_C1)
        throw std::runtime_error("Unexpected unrectified eye geometry");
    uLong crc = crc32(0, Z_NULL, 0);
    unsigned sum = 0, count = 0;
    for (size_t y = 0; y < image.getHeight(); ++y) {
        const auto* row = image.getPtr<sl::uchar1>() + y * image.getStepBytes();
        crc = crc32(crc, row, image.getWidth());
        if (y % 32 == 0)
            for (size_t x = 0; x < image.getWidth(); x += 32) { sum += row[x]; ++count; }
    }
    return {static_cast<uint32_t>(crc), double(sum) / count};
}

static void calibration(sl::Camera& camera, std::ostream& out) {
    const auto info = camera.getCameraInformation();
    const auto& config = info.camera_configuration;
    out << "sdk " << sl::Camera::getSDKVersion() << "\nserial " << info.serial_number
        << "\nfirmware " << config.firmware_version << ' ' << info.sensors_configuration.firmware_version
        << "\ngeometry IMAGE_axes_right_down_forward METERS\n";
    const auto& rect = config.calibration_parameters;
    for (const auto* calibration : {&rect, &config.calibration_parameters_raw}) {
        out << (calibration == &rect ? "rectified" : "raw") << "_baseline_m " << calibration->getCameraBaseline() << '\n';
        for (const auto* eye : {&calibration->left_cam, &calibration->right_cam}) {
            out << (eye == &calibration->left_cam ? "left " : "right ") << eye->image_size.width << ' '
                << eye->image_size.height << ' ' << eye->fx << ' ' << eye->fy << ' ' << eye->cx << ' ' << eye->cy;
            for (auto value : eye->disto) out << ' ' << value;
            out << '\n';
        }
        out << "stereo_transform";
        for (auto value : calibration->stereo_transform.m) out << ' ' << value;
        out << '\n';
    }
    out << "camera_imu_transform";
    for (auto value : info.sensors_configuration.camera_imu_transform.m) out << ' ' << value;
    out << '\n';
}

struct Controls {
    int automatic = -1, exposure = -1, gain = -1;
    explicit Controls(sl::Camera& camera) {
        check(camera.getCameraSettings(sl::VIDEO_SETTINGS::AEC_AGC, automatic), "read auto exposure");
        check(camera.getCameraSettings(sl::VIDEO_SETTINGS::EXPOSURE, exposure), "read exposure");
        check(camera.getCameraSettings(sl::VIDEO_SETTINGS::GAIN, gain), "read gain");
    }
    void restore(sl::Camera& camera) const {
        if (!automatic) {
            check(camera.setCameraSettings(sl::VIDEO_SETTINGS::EXPOSURE, exposure), "restore exposure");
            check(camera.setCameraSettings(sl::VIDEO_SETTINGS::GAIN, gain), "restore gain");
        }
        check(camera.setCameraSettings(sl::VIDEO_SETTINGS::AEC_AGC, automatic), "restore exposure mode");
    }
};

static void capture(const fs::path& dir, const fs::path& settings, const std::string& mode, int frames, bool record) {
    const auto devices = sl::Camera::getDeviceList(sl::BUS_TYPE::USB);
    std::vector<sl::DeviceProperties> zeds;
    for (const auto& device : devices)
        if (device.camera_model == sl::MODEL::ZED2i) zeds.push_back(device);
    if (zeds.size() != 1 || zeds[0].camera_state != sl::CAMERA_STATE::AVAILABLE)
        throw std::runtime_error("Expected exactly one available physical ZED 2i");
    const auto serial = std::to_string(zeds[0].serial_number);
    rgbd_camera::DeviceLock lock;
    lock.acquire("zed:" + serial);
    const auto factory = settings / ("SN" + serial + ".conf");
    fs::copy_file(factory, dir / "factory.conf");
    rgbd_camera::ZedSensorBinding sensor;
    sensor.prepare(serial);
    rgbd_camera::ZedMetadata metadata;
    metadata.open(zeds[0].path.c_str(), "", "");
    sl::Camera camera;
    sl::InitParameters init;
    init.input.setFromSerialNumber(zeds[0].serial_number);
    init.optional_settings_path = settings.c_str();
    init.camera_resolution = sl::RESOLUTION::HD720;
    init.camera_fps = 30;
    init.depth_mode = sl::DEPTH_MODE::NONE;
    init.coordinate_system = sl::COORDINATE_SYSTEM::IMAGE;
    init.coordinate_units = sl::UNIT::METER;
    init.sensors_required = true;
    init.open_timeout_sec = 6;
    check(camera.open(init), "open live ZED");
    Controls original(camera);
    auto info = ledger(dir / "session.txt");
    calibration(camera, info);
    info << "generation " << first_line("/proc/sys/kernel/random/uuid")
         << "\nboot_id " << first_line("/proc/sys/kernel/random/boot_id")
         << "\nexposure_us_supported " << camera.isCameraSettingSupported(sl::VIDEO_SETTINGS::EXPOSURE_TIME)
         << "\noriginal_auto_exp_gain " << original.automatic << ' ' << original.exposure << ' ' << original.gain << '\n';
    try {
        if (mode == "auto") check(camera.setCameraSettings(sl::VIDEO_SETTINGS::AEC_AGC, 1), "select auto exposure");
        else check(camera.setCameraSettings(sl::VIDEO_SETTINGS::EXPOSURE, std::stoi(mode)), "select fixed exposure");
        for (int i = 0; i < 15; ++i) {
            check(camera.grab(), "settle controls");
            metadata.match(camera.getTimestamp(sl::TIME_REFERENCE::IMAGE).getNanoseconds());
        }
        int exposure_us = -1;
        auto exposure_rc = camera.getCameraSettings(sl::VIDEO_SETTINGS::EXPOSURE_TIME, exposure_us);
        info << "exposure_us_query " << sl::toString(exposure_rc) << ' ' << exposure_us << '\n';
        if (record) check(camera.enableRecording(sl::RecordingParameters((dir / "stereo.svo2").c_str(),
                                                                        sl::SVO_COMPRESSION_MODE::LOSSLESS)), "start SVO2");
        auto captures = ledger(dir / "captures.csv");
        captures << "index,image_ns,host_receive_ns,sdk_center_ns,uvc_sequence,uvc_pts,uvc_ns,exposure_control,"
                    "latched_imu_ns,sdk_drop_count,left_crc,right_crc,left_mean,right_mean,host_before_ns,sdk_current_ns,host_after_ns\n";
        auto imu = imu_ledger(dir);
        sl::Mat left, right;
        for (int i = 0; i < frames; ++i) {
            check(camera.grab(), "grab");
            const auto received = host_ns();
            const auto stamp = camera.getTimestamp(sl::TIME_REFERENCE::IMAGE).getNanoseconds();
            const auto event = metadata.match(stamp);
            const auto before = host_ns();
            const auto current = camera.getTimestamp(sl::TIME_REFERENCE::CURRENT).getNanoseconds();
            const auto after = host_ns();
            const auto center = camera.getTimestamp(sl::TIME_REFERENCE::IMAGE_CENTER_OF_EXPOSURE).getNanoseconds();
            int setting = -1;
            check(camera.getCameraSettings(sl::VIDEO_SETTINGS::EXPOSURE, setting), "read exposure control");
            sl::SensorsData latched;
            check(camera.getSensorsData(latched, sl::TIME_REFERENCE::IMAGE), "read latched IMU");
            imu_batch(camera, i, imu);
            const auto l = read_eye(camera, left, sl::VIEW::LEFT_UNRECTIFIED_GRAY);
            const auto r = read_eye(camera, right, sl::VIEW::RIGHT_UNRECTIFIED_GRAY);
            captures << i << ',' << stamp << ',' << received << ',' << center << ',';
            if (event) captures << event->sequence << ',' << event->pts << ',' << event->kernel_ns;
            else captures << ",,";
            captures << ',' << setting << ',' << latched.imu.timestamp.getNanoseconds() << ',' << camera.getFrameDroppedCount()
                     << ',' << l.crc << ',' << r.crc << ',' << l.mean << ',' << r.mean << ',' << before << ',' << current << ',' << after << '\n';
            if (i == 0) std::cout << "CAPTURING" << std::endl;
            if (!record && i > 0 && fs::exists(dir / "stop")) break;
        }
        if (record) camera.disableRecording();
        captures.close();
        imu.close();
    } catch (...) {
        original.restore(camera);
        throw;
    }
    original.restore(camera);
    camera.close();
    sensor.restore();
}

static void replay(const fs::path& recording, const fs::path& settings, const fs::path& dir) {
    sl::Camera camera;
    sl::InitParameters init;
    init.input.setFromSVOFile(recording.c_str());
    init.optional_settings_path = settings.c_str();
    init.svo_real_time_mode = false;
    init.depth_mode = sl::DEPTH_MODE::NONE;
    check(camera.open(init), "open SVO2");
    auto rows = ledger(dir / "decoded.csv");
    auto imu = imu_ledger(dir);
    // Downsample the full left field for choosing motion holds independently of pose output.
    auto scene = ledger(dir / "left_160x90.gray");
    rows << "image_ns,left_crc,right_crc,imu_samples\n";
    sl::Mat left, right;
    const auto frames = camera.getSVONumberOfFrames();
    if (frames <= 0) throw std::runtime_error("Empty SVO2");
    for (int i = 0; i < frames; ++i) {
        check(camera.grab(), "replay grab");
        const auto l = read_eye(camera, left, sl::VIEW::LEFT_UNRECTIFIED_GRAY);
        const auto r = read_eye(camera, right, sl::VIEW::RIGHT_UNRECTIFIED_GRAY);
        if (i == 0) {
            save_rectified(camera, sl::VIEW::LEFT_GRAY, dir / "rectified_left.pgm");
            save_rectified(camera, sl::VIEW::RIGHT_GRAY, dir / "rectified_right.pgm");
        }
        for (size_t y = 0; y < left.getHeight(); y += 8) {
            char row[160];
            const auto* pixels = left.getPtr<sl::uchar1>() + y * left.getStepBytes();
            for (size_t x = 0; x < sizeof(row); ++x) row[x] = static_cast<char>(pixels[8*x]);
            scene.write(row, sizeof(row));
        }
        const auto count = imu_batch(camera, i, imu);
        rows << camera.getTimestamp(sl::TIME_REFERENCE::IMAGE).getNanoseconds() << ',' << l.crc << ',' << r.crc << ',' << count << '\n';
    }
    rows.close();
}

int main(int argc, char** argv) try {
    umask(0077);
    if (argc != 6) throw std::runtime_error("usage: zed_timing_probe NEW_DIR SETTINGS {live|live-metadata} {auto|1..100} FRAMES, or NEW_DIR SETTINGS replay FILE 0");
    const fs::path dir = fs::absolute(argv[1]), settings = fs::absolute(argv[2]);
    if (!fs::create_directory(dir)) throw std::runtime_error("Choose a new output directory");
    sl::Camera::setTimestampClock(sl::TIMESTAMP_CLOCK::MONOTONIC_CLOCK);
    if (std::string(argv[3]) == "replay") replay(argv[4], settings, dir);
    else {
        const std::string mode = argv[4];
        const int count = std::stoi(argv[5]);
        const std::string action = argv[3];
        if ((action != "live" && action != "live-metadata") || (mode != "auto" && (std::stoi(mode) < 1 || std::stoi(mode) > 100)) ||
            count < 2 || count > (action == "live-metadata" ? 12000 : 2400)) throw std::runtime_error("Invalid capture configuration");
        capture(dir, settings, mode, count, action == "live");
    }
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
