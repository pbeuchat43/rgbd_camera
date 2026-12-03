# Camera interface v1

The `rgbd_camera_interfaces` ROS package is independent of the SDK and provider.
Package 0.3.0 adds clock recovery state and rejection counters to `Status`.
It retains the schema 2 `CaptureReference` and depth exposure timing introduced
in 0.2.0. All consumers, including detector, overlays and recorder,
must rebuild together; ROS wire compatibility with earlier packages is not retained.
`Motion` embeds schema 2 but leaves exposure fields zero (not applicable).
The reusable C++ `Provider` API is in `rgbd_camera/provider.hpp`; it has no ROS
or camera SDK types. One owner calls start, polls bounded products, then stops.
Providers must own their returned storage and stop on terminal faults.

## Ownership and configuration

Starting `camera_node` or explicitly loading `rgbd_camera::CameraNode` starts
capture. Discovery (`camera_discover --backend oak|realsense|zed`) lists SDK-visible
IDs/state/protocol without starting capture. OAK discovery reads descriptors;
RealSense discovery probes device controls and requires USB access. Full sensor
calibration and stream selection belong to the selected session. An empty selection
requires exactly one available descriptor. Multiple candidates are rejected, even
if one might later prove incompatible. No fallback device is silently selected.

The OAK backend requires RVC2, CAM_A/B/C and a calibrated B/C stereo pair. The
resolved device, USB link and integrated IMU model are reported in status.
The RealSense backend requires D455 (product ID `0B5C`), firmware `5.17.0.10`
with librealsense `2.56.5`, and matching supported BGR8/Z16 profiles:
640×480 at 30 Hz (60 Hz for output requests above 30 Hz), or 1280×720 at 30 Hz.
An unavailable backend or native-rate profile fails explicitly.
RealSense startup remains unpublished until all enabled streams have two seconds
of valid, increasing clock and sequence observations. A startup frame-counter
restart resets that window; a sequence regression after readiness is terminal.
SDK exclusivity plus a per-user advisory lock prevent concurrent owners. Other
software must also respect SDK exclusivity; the lock is not a cross-user security
boundary. Shutdown releases the pipeline/device and lock. There is no automatic
reconnect or workload restart. A terminally failed node stays observable in
`error` with its hardware closed until explicitly restarted/unloaded.

All parameters are startup-only and have read-only ROS descriptors. A change
requires a coordinated owner restart, which creates a new generation. Consumers
may subscribe/unsubscribe; they cannot modify exposure, geometry or capture rate.

| Parameter | Default | Accepted values / meaning |
| --- | --- | --- |
| `backend` | `oak` | Explicit family: `oak` or `realsense`; must be enabled in this build |
| `device_id` | empty | Exact SDK identity, or exactly one available device |
| `fps` | 10.0 | Finite 1–60 Hz request; hardware rate is measured separately |
| `width`, `height` | 0, 0 | Both zero select OAK 640×640 or D455 640×480; explicit legacy dimensions or 1280×720 accepted. The 720p profile allows 1–30 Hz requests |
| `pairing_tolerance_ms` | 5.0 | 0.1–50 ms, strictly less than half a frame period |
| `max_frame_age_ms` | 500.0 | 10–2000 ms; maximum source age at admission |
| `startup_timeout_s` | 30.0 | 5–120 s first raw-pair deadline; synchronous SDK open cannot be preempted |
| `stall_timeout_s` | 2.0 | 1–30 s, greater than one frame period; no raw pair progress |
| `publish_images` | false | Enable the extra standard image/CameraInfo branches |
| `timestamp_policy` | `recover` | Drop and count inadmissible mapped timestamps, and recover mapping discontinuities with a new generation; `strict` makes these faults terminal |
| `enable_imu` | false | Enable independent accel/gyro; OAK requests 100 Hz each, D455 selects each sensor's lowest advertised rate up to 400 Hz |
| `optical_frame` | `<backend>_rgb_optical_frame` | Rectified virtual RGB optical coordinate frame |
| `imu_frame` | `oak_imu_native_frame` or `realsense_imu_frame` | Backend-declared IMU axes/origin, distinct from optical frame |

`use_sim_time=true` is rejected for this physical provider. Exposure remains the
SDK default auto exposure except for the explicit OAK stereo settings below.
The provider does not write device calibration, flash firmware, change stored
settings or expose projector controls.

## Images and exact association

### Optional odometry input (package 0.4.0)

`publish_stereo=true` exports mono8 `~/stereo/left/image` and
`~/stereo/right/image`, matching `camera_info` topics and the atomic
`~/stereo/capture` sidecar. Stereo is supported at 30 Hz only: raw OAK 640×400,
or startup-validated rectified D455 640×480. Each image keeps its own actual
exposure midpoint; the sidecar header is the later midpoint, mapped with the
fixed session offset. It retains both source references and the stereo calibration
fingerprint. The maximum admitted midpoint skew is 1 ms. Buffers are bounded;
sequence gaps and rejected/stale pairs remain observable in Status.

`left_frame` and `right_frame` default to `<backend>_left_optical_frame` and
`<backend>_right_optical_frame`. The provider publishes measured internal static
transforms from the existing RGB optical frame to stereo and enabled IMU frames.
It does not publish robot mounting transforms or odometry TF. OAK EEPROM
translation is converted from centimetres to metres. Raw stereo uses delivered
intrinsics and distortion; D455 rectification requires matching K, zero D,
identity relative rotation and a positive horizontal left-to-right baseline.
Unsupported geometry fails explicitly; model names alone do not select rectification.

`combine_imu=true` requires stereo and `enable_imu=true`. OAK additionally requires
explicit `imu_rate_hz=200`; otherwise zero preserves legacy rate selection.
The optional `~/imu/combined` sample keeps the gyro timestamp and interpolates
only between bracketing acceleration samples. Bracket gaps are at most 10 ms for
OAK and 50 ms for D455. Each queue holds at most 200 samples; stale, unbracketed
and overflowed input is counted and never extrapolated. Orientation is unavailable;
all-zero acceleration/angular-velocity covariance means unknown as specified by
sensor_msgs/Imu. Raw independent motion topics remain available when enabled.
Stereo and combined IMU readiness expire independently in Status.

OAK's 16-message nonblocking IMU host queue drains one atomic snapshot per poll,
at most 320 reports (16 × 10 paired entries × 2). D455 retains its 20-report bound.
OAK XLink chunking is disabled, preserving the measured transport correction.
The explicit OAK fixture preset uses `mono_exposure_us=20000`, `mono_iso=800`;
both zero preserve auto exposure. Those settings do not establish moving-scene
image quality. Legacy Off operation adds no stereo or interpolation work.

`width=640,height=360` adds an aspect-preserving 30 Hz-or-lower RGB profile.
For D455 it requires explicit `depth_width=640,depth_height=480`; the same native
depth selection can accompany 720p RGB. Zero native-depth dimensions preserve
the legacy matched native RGB/depth selection. Stereo requires native 640×480
depth/IR concurrently, with no fallback profile. Published aligned depth has the
RGB dimensions; native depth detail does not increase with that output grid.

`~/frames` is the authoritative matched-pair interface. It contains two standard
`sensor_msgs/Image` records, their matching `CameraInfo`, and metadata in one
message. Consumers retain a const shared pointer or their own copy; they must not
annotate shared storage. A detection must retain the capture reference and
calibration identity from its actual inference input. It must not fetch the latest
depth after asynchronous inference completes.

Identity is `(source_id, generation, stream_id, sequence)`: stable device identity,
random session UUID, named stream (`rgbd` here), and RGB device sequence.
`depth_sequence` names the associated depth
capture; the two sequences need not be equal. Both acquisition timestamps and the
signed `depth - rgb` skew are explicit. A session restart, clock fault or geometry
change invalidates old associations. Consumers reset their bounded retained work
on a new generation. `header.frame_id` is a coordinate frame, never a capture ID.

The OAK pipeline requests a 640×640 undistorted RGB image using STRETCH by default,
or 1280×720 using aspect-preserving CROP. Both use 640×400 stereo inputs,
DENSITY/subpixel depth aligned to that virtual RGB image, and a
device Sync node. Sync attempts are finite (one): groups outside the configured
tolerance are exposed to host diagnostics and discarded, instead of hiding all
input progress. The host independently checks size, geometry, time, sequence,
skew and age. Excess skew/age is recoverable rejection; it increments counters.
Persistent rejection makes the accepted stream unavailable without closing the
camera. Device/pipeline loss, invalid geometry, or a raw device clock/sequence
reset are terminal. Mapped-clock recovery follows the policy below. A process
running is not proof of valid frame delivery.

D455 uses independent native color/depth streams at the selected dimensions:
30 Hz for requests through 30 Hz, or 60 Hz for higher requests at 640×480 only.
It pairs the oldest retained frames within half a
native frame period without reusing frames, then admits
pairs at the requested output `fps`. Native capture and publication rates are
distinct. Actual exposure skew is retained and passes the same host gate; the
default 5 ms tolerance is unchanged. Unsynchronized streams may be rejected.
Selecting rates that do not divide the native rate, such as 20/25 Hz from 30 Hz
or 35 Hz from 60 Hz, produces nonuniform native-frame intervals; it does not
synthesize uniformly spaced exposures. The selected native rate is
included in backend metadata and the calibration fingerprint.
RGB is rectified into a virtual camera using the selected color intrinsics.
Each calibrated depth point is transformed into that RGB coordinate system,
projected to the nearest pixel, and stored as RGB optical Z in millimetres.
The nearest Z wins collisions. Unsampled pixels remain invalid; no hole filling
or SDK alignment that retains depth-camera Z is substituted.

`rgb` is packed `bgr8`. `depth` is little-endian `16UC1`, millimetres of optical Z
(not Euclidean range), with zero invalid. Both use the RGB optical frame: x right,
y down, z forward, positions in metres after multiplying depth by 0.001. Aligned
depth is resampled across camera viewpoints; occlusions/holes remain invalid.
Equal image dimensions do not establish valid correspondence by themselves.

For OAK, intrinsics are taken from the SDK's per-output transformation after rectification
and STRETCH. RGB and depth virtual intrinsics must agree. CameraInfo uses those K/P
values, identity R and zero distortion for the rectified output. `calibration_id`
is SHA-256 of the EEPROM calibration JSON plus output geometry/convention and K.
For D455, the hash covers native intrinsics and distortion, depth-to-color
extrinsics, depth scale, selected profile/device/firmware identity and the virtual
camera/projection convention. Unsupported distortion is rejected. Raw calibration
is not published. No physical object-centre or metric accuracy is
established by the projection equation `X=(u-cx)Z/fx`, `Y=(v-cy)Z/fy`.

Optional topics are `~/rgb/image_rect`, `~/rgb/camera_info`,
`~/depth/image_rect` and `~/depth/camera_info`. They preserve acquisition headers
but do not independently carry generation/capture identity. Use the atomic bundle
for exact research associations; ordinary image tools may use the standard branch.
External recording must record the bundle to preserve this complete contract.

## Clocks and freshness

Schema 2 adds `exposure_midpoint_ns` and `exposure_duration_ns` in the capture
reference, plus independent `depth_exposure_midpoint_ns` and
`depth_exposure_duration_ns` in Frame. Values are signed nanoseconds; zero means
unknown. Duration is nonnegative and at most one second; a known duration requires
a known midpoint, and a known midpoint cannot exceed receipt. Existing
`acquisition_ns`, depth pairing/skew and standard RGB-D headers retain their
previous meaning. D455 acquisition already uses its SDK exposure midpoint; OAK
preserves its legacy timestamp and supplies the explicit MIDDLE timestamp
separately. OAK aligned-depth exposure is unknown until a documented sensor
association is established; it is not copied from RGB or inferred from receipt.
Consumers must preserve these fields atomically. Cone/pose association uses the
explicit RGB midpoint when known, never a guessed offset from legacy event time.

DepthAI maps device acquisition timestamps into host `steady_clock`. On the tested
Linux platform this is monotonic time, labeled `linux_monotonic:<boot UUID>`.
Nanoseconds remain int64, including ROS metadata. `received_ns` records host receipt
before copying SDK image data; delivery time is not substituted for acquisition.
Device/host time synchronization error is not bounded by this slice.
The SDK's continuously updated estimate can put a fast IMU report slightly after
its host receipt. OAK therefore declares a 5 ms IMU admission allowance, preserving
the reported acquisition timestamp. This is a policy cap, not a synchronization
accuracy claim. Larger leads, nonpositive timestamps and mapped regressions are
omitted and counted in recovery mode; image timing limits are unchanged. See
[Luxonis host-clock synchronization](https://docs.luxonis.com/software-v3/depthai/depthai-components/device#host-clock-syncing).

D455 enables SDK `GLOBAL_TIME` on each participating sensor and waits for two
continuous seconds of increasing timestamps within the clock checks across every
requested stream while its clock regression initializes. The SDK maps device
time into epoch milliseconds; the provider subtracts the session's fixed
epoch-minus-monotonic offset. Required video metadata moves readout time to the
reported exposure midpoint, handling the 32-bit microsecond wrap. Motion keeps
its own sensor timestamp. Missing video timing metadata, domain changes after
initialization, a raw sequence/time reset, or a host clock-offset
change exceeding 5 ms closes the session. The SDK's synchronization error and
RGB/depth synchronization accuracy have no measured bound here. Fast IMU delivery
can precede its SDK time estimate: samples estimated up to 5 ms after receipt are
admitted without adjusting their timestamps. Larger, still increasing IMU
estimates are individually rejected; IMU readiness expires if admissible samples
stop, while valid RGB/depth can continue. Mapped regressions are also omitted in
recovery mode; domain changes remain terminal. Each `Motion.future_tolerance_ns` declares this admission policy
(5000000 for both current backends); it is not a measured synchronization error bound.
Motion consumers must allow acquisition ≤ receipt + future_tolerance_ns, preserve
the original timestamp, and treat a permitted small negative age as fresh.
A cumulative `realsense_imu_small_future_estimates` note counts estimates within
the allowance at provider receipt, before shared admission and transport loss.
The structured `imu_clock_rejected` counter counts clock-based omissions. After
startup, individual image callbacks also tolerate up to 5 ms of clock-estimate
lead; the completed image bundle still requires both acquisition timestamps to
precede its combined receipt (the later individual receipt). Motion readers must rebuild for this
added message field; `Frame` and `CaptureReference` wire definitions are unchanged.

Camera interfaces 0.3.0 add `timestamp_policy`, `clock_state`,
`clock_discontinuities`, `last_clock_step_ns`, `clock_recovery_since_ns`,
`imu_clock_rejected` and `image_clock_rejected` to Status. All readers must rebuild.
The startup-only `timestamp_policy` is `recover` by default; `strict` retains
terminal mapped-clock checks and also stops on detected SDK discontinuities.
Recovery preserves the SDK's timestamps and the existing admission limits.
An omitted report never raises the admitted timestamp watermark. Counters count
withheld report records or images, including those drained during a recovery;
they are not estimates of losses elsewhere in the transport.

Before publishing any part of a poll, compare SDK-versus-raw clock progression.
An offset change greater than 5 ms in either direction starts a shared timing
recovery. OAK supplies raw device times for all streams; D455 supplies unwrapped
32-bit video clock metadata. D455 RSUSB does not reliably expose same-sample raw
IMU timestamps, so its video clocks detect shared corrections and its individual
IMU admission checks remain independent. The 5 ms step limit is a discontinuity
policy, not a clock-accuracy claim. A true raw sampling gap is not a clock step.

Recovery rotates the published generation, clears timing and interpolation
history, and drains without publishing while enabled streams settle for two
continuous seconds. No sample is buffered for later release. Raw RGB progress
continues to drive the device-stall check. Generation now identifies a continuous
acquisition timeline within the device session; recovery does not reopen the
device. `clock_state=recovering` and unavailable stream status persist throughout
the hold, and cumulative counters survive it. VO/VIO consumers must restart their
estimator at this boundary; an association-cache reset alone is insufficient.
The coordinated `visual_odometry` supervisor performs that restart.
ZED must associate SDK grabs with UVC metadata before this gate can observe
their clocks. See the [ZED association-loss policy](#zed-2i).

A fixed `unix_offset_ns` sampled once per session maps monotonic acquisition time
into each standard ROS header. The original monotonic time and mapping remain in
metadata. This mapping does not follow subsequent wall-clock/NTP corrections;
cross-device global synchronization is not claimed. Consumers on another host
cannot subtract their own monotonic clock. Bridge receipt age is separate.

`~/status` is best-effort depth 1, emitted every 200 ms and expires after 1 s in its
declared host clock. It distinguishes starting, streaming, unavailable and error,
raw pair progress, accepted acquisition progress, rejected pairs, sequence gaps,
and independent IMU progress. Loss of status itself must expire readiness.
Image sequence gaps include SDK/output queue drops; they are not an exact count
of every dropped frame at every transport boundary. IMU gaps are similarly scoped.
`Status.frames` counts admitted pairs before the publish call; it does not confirm
receipt by any consumer. Measure external delivery by comparing received capture
identities against admissions over the same acquisition interval. D455's deliberate
native-rate selection must not be counted as external transport loss.

## Optional integrated IMU

The same device owner creates the IMU branch only when `enable_imu=true`.
Unsupported requests fail clearly; disabled output creates no IMU node or topics.
The OAK request is raw accelerometer and raw gyroscope at 100 Hz each.
Actual supported rates may differ and are recorded in verification evidence.

`~/imu/accel_sample` and `~/imu/gyro_sample` contain `Motion` messages with separate
sensor time/counter, session identity, sensor model, native-axis declaration and
a standard `sensor_msgs/Imu`. The corresponding `~/imu/accel` and `~/imu/gyro`
standard topics support external tools. Each sensor preserves its own acquisition
time; repeated reports in SDK batches are deduplicated. The `accel` and `gyro`
stream identities have independent, monotonically increasing published sequences;
`sensor_sequence` preserves the original vendor counter, which may wrap.
Acceleration is m/s²,
angular velocity rad/s. Orientation and the other sensor field are unavailable
(`covariance[0] = -1`); the present field has zero covariance meaning unknown,
not perfect certainty. No interpolation, gravity removal or orientation fusion
is performed.

RAW uses the sensor's native axes; it is not relabeled as RGB optical or robot
body data. A physical sensor-to-camera transform must be established separately
before fusion. Mounting transforms belong to composition. RealSense's SDK returns
motion in depth-oriented axes (x right, y down, z forward) at the IMU origin,
labeled `sdk_depth_oriented_at_imu_origin`. This is neither die-native axes nor
the RGB camera origin. SDK default motion correction is retained. D455 accel and
gyro have independent supported rates; no combined or interpolated IMU is emitted.
The [Luxonis IMU documentation](https://docs.luxonis.com/software-v3/depthai/depthai-components/nodes/imu)
describes raw versus transformed reports; actual support remains SDK/device-specific.

## Bounded processing and reuse

OAK Device Sync input queues and host image output are nonblocking depth 1. ROS frame
and standard image QoS are best-effort keep-last 1. The acquisition worker owns
the SDK and never runs inference or consumer callbacks. IMU SDK output retains
sixteen batches of at most ten paired packets (at most 320 individual sensor
reports per poll); ROS IMU queues retain four messages. No work list grows with runtime.
D455 retains at most two frames per image stream and twenty motion samples;
oldest entries are replaced when full. Its SDK queue request is four video frames
or sixteen motion frames per sensor. Intentional native-rate to output-rate admission
also produces sequence gaps, so D455 gaps do not alone indicate transport loss.

Composition is enabled explicitly with intra-process communication. SDK-to-owned
image conversion copies bytes; the optional standard image branch copies again.
In-process const consumers can share the bundle; external subscribers introduce
serialization/copies. No end-to-end zero-copy or hard latency guarantee is made.
Caller-owned ROS queues/buffers and SDK internal processing also consume memory.

These profiles are deliberately narrow. Other hardware, sizes or native rates
must extend the validated profile contract and its acceptance
evidence. It cannot silently reinterpret optical-Z depth as range, distorted
pixels as rectified, or unaligned images as aligned.

## ZED 2i

Select `backend=zed`, a decimal SDK `device_id`, `width=1280`, `height=720`
and `fps=30.0`. Discovery may omit the ID only when one ZED 2i is available.
The provider takes an exclusive lock on `zed:<serial>`, opens the SDK-selected
video node, and verifies its USB 3 link and serial-matched sensor controller.
Optional `zed_video_usb_serial` and `zed_video_usb_port` bind the video
selection to the installed site's USB descriptor and physical port.
`zed_settings_path` selects the directory containing the staged
`SN<serial>.conf`. It defaults to `$ZED_DIR/settings` or `/usr/local/zed/settings`.
The SDK requires a nonempty `HOME`. Startup checks it before opening the device.
The owner destroys partial SDK sessions and verifies restoration of the selected
controller's original usbhid binding at shutdown.

The default profile computes `NEURAL` depth on `GPU`. `zed_depth_mode=NEURAL_LIGHT`
also supports GPU and an experimental `zed_depth_device=PVA` selection.
An SDK configuration fallback at open or during capture ends the session.
`zed_capture_fps=60` requests native 60 Hz capture and SDK depth computation
capped at 30 Hz. Standard ZED depth modes and detector workloads need separate
performance evidence. Fill and temporal depth stabilization are disabled.
The colour and aligned depth share a rectified-left camera model. Invalid
depth and values outside the encodable millimetre range map to zero.

Source sequence is the unwrapped kernel video sequence from the metadata
sibling of the selected SDK node. Each published grab matches exactly one UVC
record within 1 µs of SDK IMAGE time in Linux CLOCK_MONOTONIC. The capture's
acquisition time is the matched kernel timestamp marked start of exposure.
While publishing, Status detail reports `max_sdk_uvc_delta_ns`, the largest
absolute timestamp difference among unique matches since the session opened.
It measures the software join. Physical left/right skew has no measured bound.
Host receipt is sampled when grab returns. These are software events. Neither
eye supplies a measured exposure midpoint, so both midpoint and duration fields
are zero. StereoCapture and the production VO/VIO profile are unavailable.
SDK batched IMU is used in offline comparisons. Its lack of a native sample
counter prevents admission to the current live Motion contract.

An SDK grab with zero or multiple metadata matches is discarded before the
shared clock gate. This includes an SDK time shift that breaks the join.
If matches return before the acquisition deadline and raw counters still
permit continuation, publication can resume in the same generation. A
persistent loss of matches ends the session under either timestamp policy.
The node reports `first_pair_timeout` at startup or `raw_acquisition_stalled`
after capture has started, with the unmatched-grab diagnostic. Start a new
camera session to acquire another generation. Monitor `unmatched_metadata`
in addition to `clock_discontinuities`, which counts observed mapped steps.

A verified 150 MHz presentation clock supplies the independent raw ticks for
the clock-discontinuity gate. Native sequence and PTS advance across unsigned
wraps. A reset or an ambiguous long gap ends the session. Status detail counts
unmatched SDK grabs, overwritten provider frames, SDK-reported drops, and raw
PTS wraps. A counted `cadence_disagreements` transition preserves the kernel
sequence when raw PTS spans a different number of native periods and its
elapsed time agrees with the kernel clock within a quarter-period.
`native_observed_without_grab` counts intervening captures with
metadata, including those skipped by the SDK compute cap.
`native_missing_metadata` counts intervening sequence intervals whose metadata
was unavailable to the join. A gap in an external reader can also include DDS
loss. The SDK does not identify the cause of every skipped capture.

Optional tracking loads the detector's bridge only when a tracking mode is
selected. The camera holds the current SDK grab from publication through the
bounded external-box wait. A failed clock or admission check bypasses
tracking for that grab. See the detector package for track validity, model
selection and its SDK-native output contract. Camera interfaces 0.4.0 install
the C++ bridge header and retain the 0.3.0 ROS message schemas.

Interfaces 0.5.0 add the optional reliable `~/zed_tracking_sample` topic.
The 720p30 native NEURAL/GPU bench profile accepts `zed_odometry_mode` values
`off` (default), `vo` and `vio`. The camera owner enables SDK 5.6.0 GEN_3 on
its existing handle, with IMU fusion selected only for VIO. The positional
tracking parameters are verified after enable. SDK object-tracking presets
have a separate session configuration and are excluded in these two modes.

Each admitted RGB-D capture retains its original UVC identity and acquisition
time. The sample adds the raw SDK IMAGE event, SDK pose time, detailed tracking
and fusion states, and the pose in the SDK IMAGE basis in metres. A valid
SDK pose requires exact pose/image timestamp equality. Fusion status determines
whether vision contributed. The standard exposure fields remain zero. The
camera publishes no public odometry or external IMU for this SDK contract.
