#!/usr/bin/env python3
"""On-demand ROS 2 camera ingest node for PoE RTSP and USB V4L2 cameras.

Uses hardware NVDEC on Jetson Orin Nano (CPU fallback on x86) and stays completely idle
(0% decode load) whenever no local perception node is subscribed to the image topic.
"""

import time
from typing import Callable, Optional, Protocol, Tuple
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

from rover_video_streamer.camera_config import (
    CameraSpec,
    build_gstreamer_pipeline,
    compute_camera_info_arrays,
    load_camera_spec,
)


class FrameCapture(Protocol):
    """Minimal capture interface so unit tests can inject a fake frame source."""

    def isOpened(self) -> bool: ...
    def read(self) -> Tuple[bool, Optional[np.ndarray]]: ...
    def release(self) -> None: ...


CaptureFactory = Callable[[str], FrameCapture]


def _default_gstreamer_capture(pipeline: str) -> FrameCapture:
    return cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)


class LazyCameraController:
    """Pure state machine managing on-demand capture open, frame read, idle close, and reconnect backoff."""

    def __init__(
        self,
        camera_spec: CameraSpec,
        pipeline: str,
        always_on: bool = False,
        capture_factory: CaptureFactory = _default_gstreamer_capture,
    ):
        self.camera_spec = camera_spec
        self.pipeline = pipeline
        self.always_on = bool(always_on)
        self._capture_factory = capture_factory
        self._capture: Optional[FrameCapture] = None
        self._idle_since_s: Optional[float] = None
        self._next_connect_s: float = 0.0
        self.open_count: int = 0
        self.close_count: int = 0

    @property
    def is_streaming(self) -> bool:
        return self._capture is not None

    def close(self) -> None:
        if self._capture is not None:
            try:
                self._capture.release()
            except Exception:
                pass
            self._capture = None
            self.close_count += 1
        self._idle_since_s = None

    def step(self, subscriber_count: int, now_s: float) -> Tuple[Optional[np.ndarray], Optional[str]]:
        """Advance one tick; returns (bgr_frame_or_None, status_event_or_None)."""
        demand_active = self.always_on or (subscriber_count > 0)

        if not demand_active:
            if self._capture is None:
                return None, None
            if self._idle_since_s is None:
                self._idle_since_s = now_s
            if (now_s - self._idle_since_s) >= self.camera_spec.idle_shutdown_sec:
                self.close()
                return None, 'closed_idle'
            return None, None

        # active demand cancels any pending idle shutdown timer
        self._idle_since_s = None

        if self._capture is None:
            if now_s < self._next_connect_s:
                return None, None
            try:
                candidate = self._capture_factory(self.pipeline)
                opened = bool(candidate.isOpened())
            except Exception:
                self._next_connect_s = now_s + self.camera_spec.reconnect_delay_sec
                return None, 'open_failed'
            if not opened:
                try:
                    candidate.release()
                except Exception:
                    pass
                self._next_connect_s = now_s + self.camera_spec.reconnect_delay_sec
                return None, 'open_failed'
            self._capture = candidate
            self.open_count += 1
            return None, 'opened'

        try:
            frame_ok, bgr_frame = self._capture.read()
        except Exception:
            frame_ok, bgr_frame = False, None

        valid_bgr = (
            frame_ok
            and isinstance(bgr_frame, np.ndarray)
            and bgr_frame.ndim == 3
            and bgr_frame.shape[0] > 0
            and bgr_frame.shape[1] > 0
            and bgr_frame.shape[2] == 3
        )
        if not valid_bgr:
            self.close()
            self._next_connect_s = now_s + self.camera_spec.reconnect_delay_sec
            return None, 'read_failed'

        return bgr_frame, None


def bgr_frame_to_image_msg(bgr_frame: np.ndarray, stamp, frame_id: str) -> Image:
    """Convert a contiguous uint8 BGR NumPy array directly into a sensor_msgs/Image without cv_bridge overhead."""
    if bgr_frame.ndim != 3 or bgr_frame.shape[2] != 3 or bgr_frame.shape[0] <= 0 or bgr_frame.shape[1] <= 0:
        raise ValueError(f"expected non-empty HxWx3 BGR frame, got shape {bgr_frame.shape}")
    contiguous_frame = np.ascontiguousarray(bgr_frame, dtype=np.uint8)
    image_height, image_width = contiguous_frame.shape[:2]
    msg = Image()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height = int(image_height)
    msg.width = int(image_width)
    msg.encoding = 'bgr8'
    msg.is_bigendian = False
    msg.step = int(image_width * 3)
    msg.data = contiguous_frame.tobytes()
    return msg


def build_camera_info_msg(camera_spec: CameraSpec, stamp, frame_width: int, frame_height: int) -> CameraInfo:
    """Build a synchronized sensor_msgs/CameraInfo matching the published image dimensions."""
    arrays = compute_camera_info_arrays(camera_spec, frame_width=frame_width, frame_height=frame_height)
    msg = CameraInfo()
    msg.header.stamp = stamp
    msg.header.frame_id = camera_spec.optical_frame
    msg.width = int(frame_width)
    msg.height = int(frame_height)
    msg.distortion_model = 'plumb_bob'
    msg.d = arrays['d']
    msg.k = arrays['k']
    msg.r = arrays['r']
    msg.p = arrays['p']
    return msg


class RtspCameraNode(Node):
    """On-demand ROS 2 node publishing Image + CameraInfo from cameras.yaml."""

    def __init__(
        self,
        capture_factory: CaptureFactory = _default_gstreamer_capture,
        nvdec_available: Optional[bool] = None,
        **kwargs,
    ):
        super().__init__('rtsp_camera_node', **kwargs)
        self.declare_parameter('camera_name', 'front_ptz')
        self.declare_parameter('config_path', '')
        self.declare_parameter('always_on', False)
        self.declare_parameter('decoder', 'auto')
        self.declare_parameter('stream_profile', '')

        camera_name = str(self.get_parameter('camera_name').value).strip()
        config_path = str(self.get_parameter('config_path').value).strip() or None
        always_on = bool(self.get_parameter('always_on').value)
        decoder = str(self.get_parameter('decoder').value).strip()
        stream_profile = str(self.get_parameter('stream_profile').value).strip()

        self.camera_spec = load_camera_spec(camera_name, config_path=config_path)
        self.pipeline = build_gstreamer_pipeline(
            self.camera_spec,
            decoder=decoder,
            stream_profile=stream_profile,
            nvdec_available=nvdec_available,
        )
        self.controller = LazyCameraController(
            self.camera_spec,
            self.pipeline,
            always_on=always_on,
            capture_factory=capture_factory,
        )

        self._image_pub = self.create_publisher(Image, self.camera_spec.image_topic, 5)
        self._info_pub = self.create_publisher(CameraInfo, self.camera_spec.camera_info_topic, 5)

        period_sec = 1.0 / max(1, self.camera_spec.fps)
        self._timer = self.create_timer(period_sec, self._on_timer)
        self.get_logger().info(
            f"rtsp_camera_node ready: camera='{self.camera_spec.name}', "
            f"topic='{self.camera_spec.image_topic}', frame='{self.camera_spec.optical_frame}', "
            f"always_on={always_on}"
        )

    def _on_timer(self) -> None:
        # wake stream if any downstream node subscribes to either image or camera_info
        subscriber_count = self._image_pub.get_subscription_count() + self._info_pub.get_subscription_count()
        bgr_frame, event = self.controller.step(subscriber_count, time.monotonic())

        if event == 'opened':
            self.get_logger().info(f"camera '{self.camera_spec.name}' stream opened ({self.camera_spec.source_type})")
        elif event == 'closed_idle':
            self.get_logger().info(f"camera '{self.camera_spec.name}' stream closed (no subscribers)")
        elif event == 'open_failed':
            self.get_logger().warn(
                f"camera '{self.camera_spec.name}' failed to open; retrying in {self.camera_spec.reconnect_delay_sec:.1f} s"
            )
        elif event == 'read_failed':
            self.get_logger().warn(
                f"camera '{self.camera_spec.name}' frame read failed; reconnecting in {self.camera_spec.reconnect_delay_sec:.1f} s"
            )

        if bgr_frame is None:
            return

        stamp = self.get_clock().now().to_msg()
        image_msg = bgr_frame_to_image_msg(bgr_frame, stamp, self.camera_spec.optical_frame)
        info_msg = build_camera_info_msg(self.camera_spec, stamp, image_msg.width, image_msg.height)
        self._image_pub.publish(image_msg)
        self._info_pub.publish(info_msg)

    def destroy_node(self) -> None:
        self.controller.close()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = RtspCameraNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
