"""Fake /theta/capture for simulation: no camera, same interface."""
import json
import os
import re
import threading
import time
from datetime import datetime, timezone

import cv2
import numpy as np
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image

from theta_x_ros_interfaces.srv import Capture

ORIGINS = ('mission', 'operator')
SESSION_ID = re.compile(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,127}')
PROFILE = re.compile(r'[0-9]+x[0-9]+')


def image_to_bgr(msg):
    """Convert a sensor_msgs/Image to a BGR array, or None for unknown encodings."""
    enc = msg.encoding.lower()
    channels = {'bgr8': 3, 'rgb8': 3, 'bgra8': 4, 'rgba8': 4, 'mono8': 1}.get(enc)
    if channels is None:
        return None
    data = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    rows = data.reshape(msg.height, msg.step)[:, :msg.width * channels]
    img = rows.reshape(msg.height, msg.width, channels)
    if enc == 'rgb8':
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    if enc == 'rgba8':
        return cv2.cvtColor(img, cv2.COLOR_RGBA2BGR)
    if enc == 'bgra8':
        return cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
    if enc == 'mono8':
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    return img.copy()


def placeholder(lines, width=640, height=480):
    img = np.full((height, width, 3), 60, dtype=np.uint8)
    for i, text in enumerate(lines):
        cv2.putText(img, text, (20, 60 + 40 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                    (255, 255, 255), 2, cv2.LINE_AA)
    return img


def side_by_side(left, right):
    height = max(left.shape[0], right.shape[0])

    def fit(img):
        if img.shape[0] == height:
            return img
        width = int(round(img.shape[1] * height / img.shape[0]))
        return cv2.resize(img, (width, height))
    return np.hstack([fit(left), fit(right)])


class FakeThetaCapture(Node):

    def __init__(self, **kwargs):
        super().__init__('theta_fake', **kwargs)
        p = self.declare_parameter
        self.still_delay_s = p('still_delay_s', 13.0).value
        self.extra_delay_s = p('extra_delay_s', 0.0).value
        self.frame_wait_s = p('frame_wait_s', 1.0).value
        self.output_dir = os.path.expanduser(
            p('output_dir', '~/fake_camera_captures').value)
        self.fail_call = p('fail_call', False).value
        topics = {
            'left': p('left_image_topic', '/left_camera/image').value,
            'right': p('right_image_topic', '/right_camera/image').value,
        }
        self.group = ReentrantCallbackGroup()
        self.frames = {}
        self.frames_lock = threading.Lock()
        for label, topic in topics.items():
            if topic:
                self.create_subscription(
                    Image, topic, lambda m, lb=label: self._on_image(lb, m), 1,
                    callback_group=self.group)
        self.busy = threading.Lock()
        self.create_service(Capture, '/theta/capture', self._serve,
                            callback_group=self.group)
        self.get_logger().info(
            f'fake /theta/capture ready: {self.still_delay_s:.1f} s per still, '
            f'topics {topics}, output {self.output_dir}')

    def _on_image(self, label, msg):
        with self.frames_lock:
            self.frames[label] = (time.monotonic(), msg)

    def _frame(self, label, deadline):
        while True:
            with self.frames_lock:
                got = self.frames.get(label)
            if got and time.monotonic() - got[0] <= self.frame_wait_s:
                img = image_to_bgr(got[1])
                if img is not None:
                    return img
            if time.monotonic() >= deadline:
                return None
            time.sleep(0.05)

    def _serve(self, req, res):
        if req.origin not in ORIGINS:
            res.success = False
            res.reason = f'origin {req.origin!r} not allowed (mission or operator)'
            return res
        if not req.session_id:
            res.success, res.reason = False, 'session_id is required'
            return res
        if req.session_id == 'unassigned' or not SESSION_ID.fullmatch(req.session_id):
            res.success, res.reason = False, 'invalid session ID'
            return res
        if req.profile not in ('', '11K') and not PROFILE.fullmatch(req.profile):
            res.success, res.reason = False, f'invalid profile {req.profile!r} (empty, 11K or WIDTHxHEIGHT)'
            return res
        if not self.busy.acquire(blocking=False):
            res.success, res.reason = False, 'busy: a still is being taken'
            return res
        try:
            self._take(req, res)
        finally:
            self.busy.release()
        return res

    def _take(self, req, res):
        deadline = time.monotonic() + self.frame_wait_s
        time.sleep(self.still_delay_s + max(0.0, self.extra_delay_s))
        if self.fail_call:
            res.success, res.reason = False, 'fault injected'
            return
        stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
        left, right = self._frame('left', deadline), self._frame('right', deadline)
        sources = {'left': 'topic' if left is not None else 'placeholder',
                   'right': 'topic' if right is not None else 'placeholder'}
        lines = ['FAKE THETA', f'session {req.session_id}', stamp]
        if left is None:
            left = placeholder(lines + ['left'])
        if right is None:
            right = placeholder(lines + ['right'])
        session = os.path.join(self.output_dir, req.session_id)
        os.makedirs(session, exist_ok=True)
        name = f'theta_{stamp}.jpg'
        path = os.path.join(session, name)
        cv2.imwrite(path, side_by_side(left, right))
        meta = {'fake': True, 'camera': 'theta', 'origin': req.origin,
                'session_id': req.session_id, 'profile': req.profile,
                'image_source': sources}
        with open(path + '.json', 'w') as f:
            json.dump(meta, f, indent=2)
        res.success, res.reason, res.file = True, '', name


def main(args=None):
    rclpy.init(args=args)
    node = FakeThetaCapture()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
