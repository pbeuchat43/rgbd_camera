#!/usr/bin/env python3
"""Exercise one live ZED profile on a reserved host and an isolated ROS domain."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor

from verify_hardware import Observer, percentile, require, stop


class ZedObserver(Observer):
    def frame(self, msg):
        super().frame(msg)
        require(msg.backend == "zed-sdk-5.6.0", "unexpected SDK identity")
        require(msg.rgb.step == 3 * self.width and msg.depth.step == 2 * self.width and
                not msg.depth.is_bigendian, "invalid packed encoding")
        require(msg.capture.sequence == msg.depth_sequence and
                msg.capture.acquisition_ns == msg.depth_acquisition_ns, "left/depth grab mismatch")
        require(all(x == 0 for x in (msg.capture.exposure_midpoint_ns, msg.capture.exposure_duration_ns,
                                    msg.depth_exposure_midpoint_ns, msg.depth_exposure_duration_ns)),
                "unsupported USB exposure timing")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--executable", type=Path, required=True)
    p.add_argument("--device", required=True)
    p.add_argument("--settings", type=Path, required=True)
    p.add_argument("--mode", choices=["NEURAL", "NEURAL_LIGHT"], default="NEURAL")
    p.add_argument("--processor", choices=["GPU", "PVA"], default="GPU")
    p.add_argument("--native-fps", choices=[30, 60], type=int, default=30)
    p.add_argument("--seconds", type=int, default=40)
    p.add_argument("--output", type=Path, required=True)
    args = p.parse_args()
    require(1 <= args.seconds <= 900 and os.environ.get("ROS_DOMAIN_ID") == "229", "use isolated domain 229")
    args.output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    observer = ZedObserver("zed_verify", "camera", False, 5.0, backend="zed")
    executor = SingleThreadedExecutor()
    executor.add_node(observer)
    params = ["backend:=zed", f"device_id:='{args.device}'", "width:=1280", "height:=720", "fps:=30.0",
              f"zed_capture_fps:={args.native_fps}", f"zed_settings_path:={args.settings}",
              f"zed_depth_mode:={args.mode}", f"zed_depth_device:={args.processor}"]
    command = [str(args.executable), "--ros-args", "-r", "__node:=camera"]
    for param in params:
        command.extend(["-p", param])
    try:
        with (args.output / "camera.log").open("w") as log:
            proc = subprocess.Popen(command, start_new_session=True, stdout=log, stderr=subprocess.STDOUT)
            try:
                deadline = time.monotonic() + 50
                start = None
                while time.monotonic() < deadline:
                    executor.spin_once(timeout_sec=0.1)
                    require(proc.poll() is None, "camera process exited")
                    if observer.statuses and observer.statuses[-1].state == "error":
                        raise RuntimeError(observer.statuses[-1].detail)
                    if start is None and observer.frames:
                        start = time.monotonic()
                        deadline = start + args.seconds
                require(len(observer.frames) >= 2 and observer.statuses, "no measurable camera stream")
                require(observer.statuses[-1].state == "streaming", observer.statuses[-1].detail)
            finally:
                stop(proc)
        first, last = observer.frames[0], observer.frames[-1]
        elapsed = (last["acquisition_ns"] - first["acquisition_ns"]) / 1e9
        require(elapsed >= args.seconds - 1, "insufficient coverage")
        require(observer.depth_sample["valid_fraction"] > 0, "depth entirely invalid")
        status = observer.statuses[-1]
        result = dict(mode=args.mode, processor=args.processor, native_fps=args.native_fps, duration_s=elapsed,
                      frames=len(observer.frames), delivery_hz=(len(observer.frames)-1)/elapsed,
                      generation=first["generation"], calibration_id=first["calibration_id"],
                      external_native_sequence_gaps=last["sequence"]-first["sequence"]+1-len(observer.frames),
                      age_ms={name: percentile(observer.age_ms, fraction)
                              for name, fraction in (("p50", .50), ("p95", .95), ("p99", .99))},
                      depth=observer.depth_sample, admitted=status.frames, rejected=status.rejected_pairs,
                      status_detail=status.detail, clock_discontinuities=status.clock_discontinuities)
        (args.output / "summary.json").write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps(result))
    finally:
        executor.shutdown(timeout_sec=5)
        observer.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
