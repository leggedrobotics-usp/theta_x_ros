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
- `/theta/record/start` accepts operator and mission requests and starts internal recording by default. Mission requests require a holder. Set `THETA_VIDEO_PROPERTY` and `THETA_VIDEO_VALUE` to the gphoto2 configuration path (relative to `/main/`) and value that your camera reports for 5.7K at 30 fps. The service checks the property before starting. It reads the camera's 300-second clip limit, records the read-back and finalizes the session when the camera ends the clip. `profile: live4k` instead records the native UVC stream to MCAP.
- `/theta/record/stop` accepts an operator request without a session ID. A mission stop uses the same origin, session ID and holder as the start. A new camera file confirms the internal recording stopped. The camera may continue reporting a saving state until photo mode is selected. A completed stop returns the session directory and includes a reason if the capture is incomplete.
- `/theta/video/transfer` is a local DDS operation for the operator. After confirming idle, supply the session ID and the recording's metadata filename. The service compares two camera reads and retains the camera copy.
- `/theta/preview/lease` takes `start`, `renew`, or `stop` and a client-defined holder. Renew every 10 seconds. The lease expires 30 seconds after its last grant or renewal. THETA restores the earlier mode when the lease ends.
- The trusted Trigger shortcuts `/theta/mode/live`, `/theta/mode/survey`, and `/theta/photo` act as operator requests without a session ID. Manual live recording is limited to 60 seconds and stops at the 2 GiB free-space floor.
- `/theta/decoded/request` returns a single decoded image over local DDS. The service refuses the call during an internal recording or when a held live stream is unavailable.

```sh
ros2 service call /theta/capture theta_x_ros_interfaces/srv/Capture \
  '{origin: operator, session_id: example, profile: ""}'
```

A recording excludes conflicting mode changes. An operator still ends a preview before it switches to photo mode. Status is on `/theta/status`. Native live frames are on `/theta/image_4k/compressed`. The service saves capture metadata, request logs and mounting transforms with the session. Requests without a session go into a dated directory under `unassigned/`.
