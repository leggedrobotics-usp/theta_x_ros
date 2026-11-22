FROM ros:humble-ros-base AS build
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential cmake git libusb-1.0-0-dev python3-colcon-common-extensions ros-humble-rosidl-default-generators \
    && rm -rf /var/lib/apt/lists/*
COPY uvc/ /src/uvc/
RUN /src/uvc/build.sh /opt/theta-uvc
WORKDIR /opt/camera_ws
COPY theta_x_ros/ src/theta_x_ros/
COPY theta_x_ros_interfaces/ src/theta_x_ros_interfaces/
RUN . /opt/ros/humble/setup.sh && colcon build --merge-install

FROM ros:humble-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends \
    gphoto2 ffmpeg libusb-1.0-0 usbutils iproute2 procps python3-gi python3-opencv \
    gir1.2-gstreamer-1.0 gir1.2-gst-plugins-base-1.0 gstreamer1.0-tools \
    gstreamer1.0-plugins-base gstreamer1.0-plugins-good gstreamer1.0-plugins-bad \
    ros-humble-rosbag2-py ros-humble-rosbag2-storage-mcap ros-humble-tf2-ros-py \
    && rm -rf /var/lib/apt/lists/*
COPY --from=build /opt/theta-uvc/ /opt/theta-uvc/
COPY --from=build /opt/camera_ws/install/ /opt/camera_ws/install/
COPY dds/ /opt/camera/dds/
COPY container/start.sh /opt/camera/start.sh
ENV PATH="/opt/theta-uvc/bin:${PATH}" PYTHONUNBUFFERED=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ENTRYPOINT ["/opt/camera/start.sh"]
CMD ["/opt/camera_ws/install/lib/theta_x_ros/theta_camera"]
