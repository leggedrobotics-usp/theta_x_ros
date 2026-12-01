# THETA X ROS 2 camera service

This ROS 2 Humble service controls a RICOH THETA X over PTP and publishes native 4K H.264 over UVC. Use a USB 3 port. Give one managed process exclusive access to the camera. Stop any other capture process and release any PTP automount before starting.

## Build

Place this repository in a ROS workspace's `src/` and run `colcon build` at the workspace root. The `theta_x_ros` and `theta_x_ros_interfaces` packages are siblings. The included Linux arm64 Dockerfile builds the ROS packages and the pinned Ricoh UVC helper. It uses the Jetson runtime for preview support.

For a native installation, install gphoto2, FFmpeg, libusb development tools, the ROS MCAP storage plugin and the dependencies in the package manifests. Run `uvc/build.sh <writable-install-prefix>` and put that prefix's `bin/` on `PATH`.

## Run

In each shell, source ROS Humble and the workspace's `install/setup.bash`. Use the same session root, recorder socket and lock directory in both processes. The session root must be a writable mount. The mount JSON contains two keys, `theta_link` and `insta360_base`, with a surveyed XYZ `translation` in metres and a unit XYZW `rotation` for each.

```sh
export ROS_DOMAIN_ID=93
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$(realpath dds/loopback.xml)"
export CAMERA_SESSION_ROOT=/path/to/camera-sessions
export CAMERA_MOUNTS=/path/to/mounts.json
export CAMERA_LOCK_DIR=/path/to/camera-runtime
export CAMERA_RECORDER_SOCKET="$CAMERA_LOCK_DIR/record.sock"
mkdir -p "$CAMERA_LOCK_DIR"
```

Start `ros2 run theta_x_ros camera_mcap_recorder` in one terminal and `ros2 run theta_x_ros theta_camera` in another. In isolated containers, use the same private IPC namespace. Stop active captures through their services first, then stop the camera and the recorder with Ctrl-C in that order.

At startup and after USB re-enumeration, the service sets PTP SleepDelay to zero and verifies an OFF readback of 0 or 65535. It reads AutoPowerOffDelaySec without changing it. Both raw values appear on `/theta/status` and in the container's start record. Startup fails if the sleep delay cannot be verified as OFF.

## Calls and files

- `/theta/capture` takes a still. An empty profile selects an 11K JPEG. An explicit profile is `WIDTHxHEIGHT` and must be supported by the camera. The reply gives a path relative to the session. The PTP capture and download timeout defaults to 35 seconds. Set `THETA_STILL_TIMEOUT` in the service environment to override it.
- `/theta/record/start` accepts operator and mission requests and starts internal recording by default. Mission requests require a holder. Set `THETA_VIDEO_PROPERTY` and `THETA_VIDEO_VALUE` to the gphoto2 configuration path (relative to `/main/`) and value that your camera reports for 5.7K at 30 fps; on a THETA X that is `imgsettings/imagesize` and `5760x2880`. The service checks the property before starting. It reads the camera's 300-second clip limit, records the read-back and finalizes the session when the camera ends the clip. `profile: live4k` instead records the native UVC stream to MCAP.
- `/theta/record/stop` accepts an operator request without a session ID. A mission stop uses the same origin, session ID and holder as the start. A new camera file confirms the internal recording stopped. The camera may continue reporting a saving state until photo mode is selected. A completed stop returns the session directory and includes a reason if the capture is incomplete.
- `/theta/video/transfer` is a local DDS operation for the operator. After confirming idle, supply the session ID and the recording's metadata filename. The service compares two camera reads and retains the camera copy.
- `/theta/preview/lease` takes `start`, `renew`, or `stop` and a client-defined holder. Renew every 10 seconds. The lease expires 30 seconds after its last grant or renewal. THETA restores the earlier mode when the lease ends.
- The trusted Trigger shortcuts `/theta/mode/live`, `/theta/mode/survey`, and `/theta/photo` act as operator requests without a session ID. Manual live recording is limited to 60 seconds and stops at the 2 GiB free-space floor.
- `/theta/decoded/request` returns a single decoded image over local DDS. The service refuses the call during an internal recording or when a held live stream is unavailable.

```sh
ros2 service call /theta/capture theta_x_ros_interfaces/srv/Capture \
  '{origin: operator, session_id: example, profile: ""}'
```

A recording excludes conflicting mode changes. An operator still ends a preview before it switches to photo mode. After each still, a reduced JPEG copy (at most 1920 pixels wide, `CAMERA_STILL_PREVIEW_WIDTH`) is published on `/theta/still/preview`, stamped with the time in the still's file name.

Status is on `/theta/status`, about once per second:

- the mode, capture state, holder and whether a recording or stream is active;
- battery level and charging state, and the raw ErrorInfo bitmask with its flags, also split by the camera's own classes: `power_off_flags` (the camera switches itself off), `not_shootable_flags` and `warning_flags` (it can still shoot; the board temperature warning is the only advance heat signal);
- `usb_shooting_allowed` and the raw `functional_mode`;
- in video mode, the elapsed clip time, the time left in the clip and the recordable video left in storage, otherwise `-1`;
- the active storage (`internal` or `sd`), whether it can be used, its total and free bytes and the remaining shots, read at most every 10 seconds, with the time of the reading.

No camera command is sent while the live stream runs, so these values then keep their last reading. Native live frames are on `/theta/image_4k/compressed`. The service saves capture metadata, request logs and mounting transforms with the session. Requests without a session go into a dated directory under `unassigned/`.

## Fake camera for simulation

`fake/theta_x_fake` serves `/theta/capture` (`theta_x_ros_interfaces/srv/Capture`, unchanged) with no camera, so a routine executor can be tested in simulation and later run unchanged against the real service. It depends only on `theta_x_ros_interfaces`, `rclpy`, `sensor_msgs`, NumPy and OpenCV. A matching fake for the Insta360 Link's `/insta360/capture_views` lives in the `insta360_link_ros` repository; run either one alone or both together.

### Build and run

Put this repository in a ROS 2 Humble workspace's `src/`, then:

```sh
sudo apt install python3-opencv python3-numpy
colcon build --packages-select theta_x_ros_interfaces theta_x_fake
source install/setup.bash
ros2 run theta_x_fake fake_capture
```

```sh
ros2 service call /theta/capture theta_x_ros_interfaces/srv/Capture \
  "{origin: mission, session_id: test_routine, profile: ''}"
```

The reply's `file` is the saved still's name inside `<output_dir>/<session_id>/`, as the real service gives it. The fake refuses at once, with a `reason`, an origin other than `mission` or `operator`, an empty or invalid session ID (as on the camera: up to 128 letters, digits, `_`, `.` or `-`, starting with a letter or digit, and not `unassigned`) and a profile other than empty, `11K` or `WIDTHxHEIGHT`, and refuses a second still while one is being taken as `busy`. Calls to other services are served while a still is taken.

### Images, files and delays

| Parameter | Default | Meaning |
| --- | --- | --- |
| `left_image_topic`, `right_image_topic` | `/left_camera/image`, `/right_camera/image` | `sensor_msgs/Image` frames joined side by side, standing in for the 360 image |
| `frame_wait_s` | 1.0 | a frame older than this counts as missing |
| `still_delay_s` | 13.0 | time per still, close to the real camera's 11K still |
| `output_dir` | `~/fake_camera_captures` | stills go to `<output_dir>/<session_id>/` |

A missing frame is replaced by a grey placeholder with the session and time drawn on it. Each JPEG has a JSON beside it, named `<file>.json`, with the request, the image source of each half and `"fake": true`.

### Faults

- `fail_call:=true` returns `success` false after the delay.
- `extra_delay_s:=25.0` adds to the delay, beyond a 20 s client timeout.

```sh
ros2 run theta_x_fake fake_capture --ros-args -p still_delay_s:=2.0 -p fail_call:=true
```
