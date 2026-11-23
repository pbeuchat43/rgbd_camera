#!/usr/bin/env python3
"""Measure ZED optical Z and verify the physical disconnect lifecycle on reserved Jah."""
# Copyright (c) 2026 Paul N. Beuchat. MIT License.
import argparse
from collections import Counter
from contextlib import contextmanager
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import re
from statistics import median
import struct
import subprocess
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor

from verify_hardware import percentile, require, stop
from verify_zed import ZedObserver


class BenchObserver(ZedObserver):
    def __init__(self, name):
        super().__init__(f"{name}_observer", name, False, 5.0, backend="zed")
        self.measurement = None

    @property
    def status(self):
        return self.statuses[-1] if self.statuses else None

    def frame(self, msg):
        super().frame(msg)
        if self.measurement is not None:
            self.measurement.sample(msg.depth)


class TargetDepth:
    def __init__(self, distance_m, frames, side):
        self.reference_m, self.limit, self.side = distance_m, frames, side
        self.frames = 0
        self.histogram = Counter()
        self.unpack_row = struct.Struct(f"<{side}H").unpack_from

    def sample(self, depth):
        if self.frames >= self.limit:
            return
        x, y = (depth.width - self.side) // 2, (depth.height - self.side) // 2
        data = memoryview(depth.data)
        for row in range(y, y + self.side):
            self.histogram.update(self.unpack_row(data, row * depth.step + 2 * x))
        self.frames += 1

    def summary(self):
        invalid = self.histogram[0]
        total = self.frames * self.side**2
        valid = [value / 1000 for value in self.histogram.elements() if value]
        require(total > 0 and len(valid) == total - invalid, "inconsistent target depth sample counts")
        errors = [abs(value - self.reference_m) for value in valid]
        measured = median(valid) if valid else None
        return dict(reference_m=self.reference_m, centre_roi_pixels=[self.side, self.side], frames=self.frames,
                    invalid_fraction=invalid / total, median_valid_m=measured,
                    median_signed_deviation_m=measured - self.reference_m if valid else None,
                    median_absolute_deviation_m=median(errors) if valid else None,
                    p95_absolute_deviation_m=percentile(errors, .95) if valid else None,
                    reference="operator-measured perpendicular target distance from the rectified left camera")


@contextmanager
def camera(executor, args, name):
    observer = BenchObserver(name)
    executor.add_node(observer)
    settings = ["backend:=zed", f"device_id:='{args.device}'", "width:=1280", "height:=720", "fps:=30.0",
                f"zed_capture_fps:={args.native_fps}", f"zed_settings_path:={args.settings}",
                f"zed_depth_mode:={args.mode}", f"zed_depth_device:={args.processor}"]
    if args.usb_port:
        settings.append(f"zed_video_usb_port:='{args.usb_port}'")
    command = [str(args.executable), "--ros-args", "-r", f"__node:={name}"]
    for setting in settings:
        command.extend(("-p", setting))
    try:
        with (args.output / f"{name}.log").open("w") as log:
            process = subprocess.Popen(command, start_new_session=True, stdout=log, stderr=subprocess.STDOUT)
            try:
                yield observer, process
            finally:
                stop(process)
    finally:
        executor.remove_node(observer)
        observer.destroy_node()


def wait(executor, process, condition, description, seconds=15):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)
        require(process.poll() is None, f"camera process exited while waiting for {description}")
        if condition():
            return
    raise RuntimeError(f"timeout waiting for {description}")


def healthy(observer):
    status = observer.status
    if status is None:
        return False
    require(status.state != "error", status.detail)
    return status.state == "streaming" and bool(observer.frames) and status.generation == observer.frames[-1]["generation"]


def terminal(observer):
    return observer.status is not None and observer.status.state == "error"


def rejected_start(executor, args, name, reasons):
    with camera(executor, args, name) as (observer, process):
        wait(executor, process, lambda: terminal(observer), f"{name} rejection")
        detail = observer.status.detail
        require(any(reason in detail for reason in reasons) and observer.status.frames == 0 and not observer.frames,
                f"unexpected {name} outcome: {detail}")
        return detail


def usb_sensor(serial):
    for path in Path("/sys/bus/usb/devices").iterdir():
        try:
            if ((path / "idVendor").read_text().strip(), (path / "idProduct").read_text().strip(),
                    (path / "serial").read_text().strip()) == ("2b03", "f881", serial):
                return path
        except FileNotFoundError:
            continue
    return None


def sensor_ready(serial):
    path = usb_sensor(serial)
    if path is None:
        return False
    try:
        bus = int((path / "busnum").read_text())
        device = int((path / "devnum").read_text())
    except FileNotFoundError:
        return False
    return os.access(f"/dev/bus/usb/{bus:03d}/{device:03d}", os.R_OK | os.W_OK)


def sensor_driver(serial):
    path = usb_sensor(serial)
    if path is None:
        return None
    try:
        return (path / f"{path.name}:1.0" / "driver").resolve(strict=True).name
    except FileNotFoundError:
        return None


def owner_lock_released(serial):
    # The terminal status can be visible while the provider still closes its SDK handle.
    digest = hashlib.sha256(f"zed:{serial}".encode()).hexdigest()
    path = Path(f"/tmp/rgbd-camera-{os.getuid()}") / f"{digest}.lock"
    try:
        with path.open("rb") as lock:
            fcntl.flock(lock, fcntl.LOCK_SH | fcntl.LOCK_NB)
    except BlockingIOError:
        return False
    except FileNotFoundError:
        pass
    return True


def disconnect(executor, args, observer, process, result):
    usb = Path("/sys/bus/usb/devices") / args.usb_port
    require(usb.exists(), "expected selected video USB port before the operator disconnect")
    before = len(observer.frames)
    result["contested_open"] = rejected_start(executor, args, "bench_contender",
                                               ("already owned", "requested ZED is unavailable"))
    wait(executor, process, lambda: healthy(observer) and len(observer.frames) > before,
         "incumbent camera progress after rejected claim")
    generation = observer.status.generation
    print("READY TO UNPLUG: disconnect the selected ZED cable now.", flush=True)
    wait(executor, process, lambda: not usb.exists(), "operator unplug", args.operator_timeout)
    unplug_observed = time.monotonic_ns()
    wait(executor, process, lambda: terminal(observer), "terminal camera error after unplug", 35)
    failed = observer.status
    require(failed.generation == generation and not usb.exists(), "wrong fault generation or USB port still present")
    result["disconnect"] = dict(detail=failed.detail, generation=generation, published_frames=failed.frames,
                                 error_status_minus_usb_observation_ms=(failed.observed_ns - unplug_observed) / 1e6)
    wait(executor, process, lambda: owner_lock_released(args.device), "terminal provider to release its ownership lock", 30)
    result["disconnect"]["lock_release_observed_after_error_status_ms"] = (time.monotonic_ns() - failed.observed_ns) / 1e6
    result["no_device"] = rejected_start(executor, args, "bench_absent", ("no matching ZED 2i with SDK serial",))
    require(not usb.exists(), "ZED reappeared during the no-device attempt")

    print("READY TO REPLUG: reconnect the selected ZED cable at the same port and restore its scoped USB access.", flush=True)
    wait(executor, process, lambda: usb.exists() and sensor_ready(args.device),
         "video port and readable/writable serial-selected sensor controller", args.operator_timeout)
    status_count = len(observer.statuses)
    wait(executor, process, lambda: len(observer.statuses) >= status_count + 5,
         "continued terminal status after replug")
    require(all(status.state == "error" and status.generation == generation and status.frames == failed.frames
                for status in observer.statuses[status_count:]), "old camera session recovered or admitted frames")
    require(observer.frames[-1]["acquisition_ns"] <= failed.observed_ns, "frame acquired after terminal error")
    result["replug_while_old_session_running"] = "continued terminal status without new frames"
    return generation


def run(args):
    result = dict(passed=False, mode=args.mode, processor=args.processor, native_fps=args.native_fps)
    initial_driver = sensor_driver(args.device)
    executor = SingleThreadedExecutor()
    try:
        with camera(executor, args, "bench_camera") as (observer, process):
            wait(executor, process, lambda: healthy(observer), "healthy provider", 55)
            result["initial_generation"] = observer.status.generation
            result["calibration_id"] = observer.frames[-1]["calibration_id"]
            if args.distance_m is not None:
                warm = len(observer.frames) + 30
                wait(executor, process, lambda: healthy(observer) and len(observer.frames) >= warm, "target warm-up")
                target = TargetDepth(args.distance_m, args.frames, args.roi_side)
                observer.measurement = target
                wait(executor, process, lambda: healthy(observer) and target.frames == target.limit, "target samples")
                result["target_depth"] = target.summary()
                print(json.dumps({"target_depth": result["target_depth"]}), flush=True)
                require(result["target_depth"]["median_valid_m"] is not None, "target ROI has no valid depth")
                observer.measurement = None
            if args.lifecycle:
                previous_generation = disconnect(executor, args, observer, process, result)
        if args.lifecycle:
            with camera(executor, args, "bench_restarted") as (observer, process):
                wait(executor, process, lambda: healthy(observer) and len(observer.frames) >= 30,
                     "streaming after explicit restart", 55)
                result["restarted_generation"] = observer.status.generation
                require(result["restarted_generation"] != previous_generation, "restart reused camera generation")
        final_driver = sensor_driver(args.device)
        result["stop"] = dict(process_exited=True, sensor_driver_before=initial_driver, sensor_driver_after=final_driver)
        if initial_driver == "usbhid":
            require(final_driver == initial_driver, "ordinary stop did not restore the original sensor driver")
        result["passed"] = True
    except BaseException as error:
        result["error"] = str(error)
        raise
    finally:
        (args.output / "summary.json").write_text(json.dumps(result, indent=2) + "\n")
        executor.shutdown(timeout_sec=5)
        print(json.dumps(result), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--executable", type=Path, required=True)
    parser.add_argument("--device", required=True, help="SDK serial of the reserved ZED 2i")
    parser.add_argument("--settings", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--mode", choices=("NEURAL", "NEURAL_LIGHT"), default="NEURAL")
    parser.add_argument("--processor", choices=("GPU", "PVA"), default="GPU")
    parser.add_argument("--native-fps", type=int, choices=(30, 60), default=30)
    parser.add_argument("--distance-m", type=float, help="operator-measured perpendicular distance to a flat target")
    parser.add_argument("--frames", type=int, default=60)
    parser.add_argument("--roi-side", type=int, default=64)
    parser.add_argument("--lifecycle", action="store_true", help="operator-assisted unplug, replug and explicit restart")
    parser.add_argument("--usb-port", help="selected video device sysfs port, for example 1-2.3")
    parser.add_argument("--operator-timeout", type=int, default=120)
    args = parser.parse_args()
    require(os.environ.get("ROS_DOMAIN_ID") == "225" and os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") == "LOCALHOST",
            "use isolated local ROS domain 225")
    require(re.fullmatch(r"[0-9]+", args.device) and args.executable.is_file() and args.settings.is_dir(),
            "select the reserved camera with a staged executable and calibration")
    require(args.lifecycle or args.distance_m is not None, "select a measured target, the lifecycle, or both")
    require(args.distance_m is None or math.isfinite(args.distance_m) and args.distance_m > 0,
            "target distance must be positive and finite")
    require(10 <= args.frames <= 120 and 8 <= args.roi_side <= 128 and 10 <= args.operator_timeout <= 300,
            "sample or operator timeout outside allowed bounds")
    require(not args.usb_port or re.fullmatch(r"\d+-\d+(\.\d+)*", args.usb_port), "invalid USB port")
    require(not args.lifecycle or args.usb_port, "the lifecycle test requires the selected video USB port")
    args.executable, args.settings, args.output = (path.resolve() for path in (args.executable, args.settings, args.output))
    args.output.mkdir(mode=0o700)
    os.environ["ROS_LOG_DIR"] = str(args.output / "ros-logs")
    rclpy.init(args=[])
    try:
        run(args)
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
