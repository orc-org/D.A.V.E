"""Unit and live ROS 2 node tests for camera_config and lazy rtsp_camera_node."""

from dataclasses import replace
import math
from pathlib import Path
import time
import numpy as np
import pytest
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import CameraInfo, Image

from rover_video_streamer.camera_config import (
    build_gstreamer_pipeline,
    compute_camera_info_arrays,
    load_camera_spec,
)
from rover_video_streamer.rtsp_camera_node import (
    LazyCameraController,
    RtspCameraNode,
)

CONFIG_PATH = str(Path(__file__).resolve().parent.parent / 'config' / 'cameras.yaml')


class FakeCapture:
    """In-memory capture stub mimicking OpenCV VideoCapture behavior for deterministic testing."""

    def __init__(self, open_ok: bool = True, fail_after_reads: int = -1, width: int = 32, height: int = 24):
        self._open_ok = open_ok
        self._fail_after_reads = fail_after_reads
        self._reads = 0
        self.released = False
        self._frame = np.full((height, width, 3), 120, dtype=np.uint8)

    def isOpened(self) -> bool:
        return self._open_ok and not self.released

    def read(self):
        if self.released or (self._fail_after_reads >= 0 and self._reads >= self._fail_after_reads):
            return False, None
        self._reads += 1
        return True, self._frame.copy()

    def release(self) -> None:
        self.released = True


def test_load_camera_specs_and_env_expansion():
    env = {'REOLINK_USER': 'rover', 'REOLINK_PASS': 'secret', 'FRONT_PTZ_IP': '10.0.0.61'}
    front_spec = load_camera_spec('front_ptz', config_path=CONFIG_PATH, env=env)
    rear_spec = load_camera_spec('rear_ptz', config_path=CONFIG_PATH, env=env)
    wrist_spec = load_camera_spec('wrist', config_path=CONFIG_PATH, env=env)

    assert front_spec.rtsp_sub_url == 'rtsp://rover:secret@10.0.0.61:554/Preview_01_sub'
    assert front_spec.optical_frame == 'front_ptz_camera_optical_frame'
    assert front_spec.image_topic == '/camera/front_ptz/image'
    assert rear_spec.optical_frame == 'rear_ptz_camera_optical_frame'
    assert wrist_spec.optical_frame == 'wrist_camera_optical_frame'
    assert wrist_spec.rtsp_main_url == 'rtsp://127.0.0.1:8554/wrist'

    with pytest.raises(KeyError):
        load_camera_spec('nonexistent_cam', config_path=CONFIG_PATH, env=env)


def test_build_gstreamer_pipelines_for_rtsp_and_v4l2():
    front_spec = load_camera_spec('front_ptz', config_path=CONFIG_PATH, env={})

    nvdec_pipe = build_gstreamer_pipeline(front_spec, decoder='auto', nvdec_available=True)
    assert 'nvv4l2decoder' in nvdec_pipe
    assert 'Preview_01_sub' in nvdec_pipe
    assert 'rtph264depay ! h264parse' in nvdec_pipe

    cpu_main_pipe = build_gstreamer_pipeline(front_spec, decoder='auto', stream_profile='main', nvdec_available=False)
    assert 'avdec_h264' in cpu_main_pipe
    assert 'Preview_01_main' in cpu_main_pipe

    h265_spec = replace(front_spec, codec='h265')
    h265_pipe = build_gstreamer_pipeline(h265_spec, decoder='cpu')
    assert 'rtph265depay ! h265parse ! avdec_h265' in h265_pipe

    wrist_v4l2 = replace(load_camera_spec('wrist', config_path=CONFIG_PATH, env={}), source_type='v4l2', use_mjpeg=True)
    v4l2_pipe = build_gstreamer_pipeline(wrist_v4l2)
    assert 'v4l2src device=/dev/video0' in v4l2_pipe
    assert 'image/jpeg' in v4l2_pipe and 'jpegdec' in v4l2_pipe


def test_compute_camera_info_pinhole_and_calibrated_override():
    front_spec = load_camera_spec('front_ptz', config_path=CONFIG_PATH, env={})
    pinhole = compute_camera_info_arrays(front_spec, frame_width=640, frame_height=480)
    # 90 deg HFOV -> fx = 640 / (2 * tan(45 deg)) = 320.0 px
    assert math.isclose(pinhole['k'][0], 320.0, abs_tol=1e-4)
    assert math.isclose(pinhole['k'][2], 320.0, abs_tol=1e-4)
    assert math.isclose(pinhole['k'][5], 240.0, abs_tol=1e-4)

    calibrated_k = (615.0, 0.0, 318.5, 0.0, 614.0, 241.0, 0.0, 0.0, 1.0)
    calibrated_d = (0.05, -0.1, 0.0, 0.0, 0.0)
    cal_spec = replace(front_spec, camera_matrix=calibrated_k, distortion_coefficients=calibrated_d)
    cal_arrays = compute_camera_info_arrays(cal_spec)
    assert cal_arrays['k'] == list(calibrated_k)
    assert cal_arrays['d'] == list(calibrated_d)


def test_lazy_controller_opens_on_demand_closes_when_idle_and_reconnects():
    spec = replace(
        load_camera_spec('front_ptz', config_path=CONFIG_PATH, env={}),
        idle_shutdown_sec=2.0,
        reconnect_delay_sec=1.5,
    )
    captures_to_return = [
        FakeCapture(open_ok=False),
        FakeCapture(open_ok=True, fail_after_reads=1),
        FakeCapture(open_ok=True),
    ]
    created = []

    def _factory(_pipeline: str):
        cap = captures_to_return.pop(0)
        created.append(cap)
        return cap

    ctrl = LazyCameraController(spec, 'fake-pipeline', always_on=False, capture_factory=_factory)

    # 0 subscribers -> stays completely closed
    assert ctrl.step(subscriber_count=0, now_s=0.0) == (None, None)
    assert not ctrl.is_streaming and ctrl.open_count == 0

    # subscriber arrives -> first open fails and backs off for 1.5 s
    assert ctrl.step(subscriber_count=1, now_s=1.0) == (None, 'open_failed')
    assert ctrl.step(subscriber_count=1, now_s=2.0) == (None, None)  # still in backoff

    # backoff expires -> opens cleanly, reads 1 frame, then read fails and triggers reconnect
    assert ctrl.step(subscriber_count=1, now_s=2.6) == (None, 'opened')
    frame, event = ctrl.step(subscriber_count=1, now_s=2.7)
    assert frame is not None and event is None
    assert ctrl.step(subscriber_count=1, now_s=2.8) == (None, 'read_failed')
    assert not ctrl.is_streaming

    # reconnect after backoff, then verify brief < 2.0 s dip does NOT close stream
    assert ctrl.step(subscriber_count=1, now_s=4.5) == (None, 'opened')
    assert ctrl.step(subscriber_count=0, now_s=5.0) == (None, None)
    assert ctrl.step(subscriber_count=0, now_s=6.5) == (None, None)  # 1.5 s < 2.0 s
    assert ctrl.is_streaming
    frame2, _ = ctrl.step(subscriber_count=1, now_s=6.6)
    assert frame2 is not None

    # full idle period >= 2.0 s -> cleanly releases capture
    assert ctrl.step(subscriber_count=0, now_s=7.0) == (None, None)
    assert ctrl.step(subscriber_count=0, now_s=9.1) == (None, 'closed_idle')
    assert not ctrl.is_streaming and created[-1].released


def test_lazy_controller_handles_exceptions_and_malformed_frames():
    spec = replace(
        load_camera_spec('front_ptz', config_path=CONFIG_PATH, env={}),
        idle_shutdown_sec=1.0,
        reconnect_delay_sec=1.0,
    )

    class ExplodingCapture:
        def __init__(self, mode: str):
            self._mode = mode

        def isOpened(self) -> bool:
            return True

        def read(self):
            if self._mode == 'raise_read':
                raise RuntimeError('transient gstreamer error')
            if self._mode == 'bad_shape':
                return True, np.zeros((24, 32), dtype=np.uint8)  # 2D grayscale instead of HxWx3 BGR
            return True, np.full((24, 32, 3), 80, dtype=np.uint8)

        def release(self) -> None:
            raise RuntimeError('release error should not propagate')

    attempts = ['raise_open', 'raise_read', 'bad_shape', 'good']

    def _factory(_pipeline: str):
        mode = attempts.pop(0)
        if mode == 'raise_open':
            raise RuntimeError('camera unreachable')
        return ExplodingCapture(mode)

    ctrl = LazyCameraController(spec, 'fake-pipeline', always_on=False, capture_factory=_factory)

    # factory exception -> open_failed + backoff, never crashes
    assert ctrl.step(subscriber_count=1, now_s=1.0) == (None, 'open_failed')
    assert not ctrl.is_streaming

    # read exception -> read_failed + safe release, never crashes
    assert ctrl.step(subscriber_count=1, now_s=2.5) == (None, 'opened')
    assert ctrl.step(subscriber_count=1, now_s=2.6) == (None, 'read_failed')
    assert not ctrl.is_streaming

    # malformed 2D frame -> treated as read_failed so corrupt bytes are never published
    assert ctrl.step(subscriber_count=1, now_s=4.0) == (None, 'opened')
    assert ctrl.step(subscriber_count=1, now_s=4.1) == (None, 'read_failed')
    assert not ctrl.is_streaming

    # next reconnect succeeds and yields valid BGR frame
    assert ctrl.step(subscriber_count=1, now_s=5.5) == (None, 'opened')
    frame, event = ctrl.step(subscriber_count=1, now_s=5.6)
    assert frame is not None and frame.shape == (24, 32, 3) and event is None


def test_rtsp_camera_node_live_ros2_lazy_publish_and_shutdown():
    rclpy.init()
    node = None
    sub_node = None
    try:
        node = RtspCameraNode(
            capture_factory=lambda _pipe: FakeCapture(open_ok=True, width=64, height=48),
            nvdec_available=False,
            parameter_overrides=[
                Parameter('camera_name', Parameter.Type.STRING, 'front_ptz'),
                Parameter('config_path', Parameter.Type.STRING, CONFIG_PATH),
                Parameter('always_on', Parameter.Type.BOOL, False),
            ],
        )
        # shorten idle timeout so test completes quickly
        node.controller.camera_spec = replace(node.controller.camera_spec, idle_shutdown_sec=0.25)

        # no subscribers yet -> must stay idle
        for _ in range(3):
            rclpy.spin_once(node, timeout_sec=0.05)
        assert not node.controller.is_streaming

        received_images = []
        received_infos = []
        sub_node = rclpy.create_node('test_rtsp_camera_subscriber')
        # subscribing to camera_info alone must also wake the lazy stream
        info_sub = sub_node.create_subscription(CameraInfo, '/camera/front_ptz/camera_info', received_infos.append, 5)

        info_deadline = time.monotonic() + 3.0
        while time.monotonic() < info_deadline and not received_infos:
            rclpy.spin_once(node, timeout_sec=0.05)
            rclpy.spin_once(sub_node, timeout_sec=0.05)
        assert received_infos and node.controller.is_streaming

        img_sub = sub_node.create_subscription(Image, '/camera/front_ptz/image', received_images.append, 5)
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and not received_images:
            rclpy.spin_once(node, timeout_sec=0.05)
            rclpy.spin_once(sub_node, timeout_sec=0.05)

        assert received_images and received_infos
        assert received_images[0].width == 64 and received_images[0].height == 48
        assert received_images[0].encoding == 'bgr8'
        assert received_images[0].header.frame_id == 'front_ptz_camera_optical_frame'
        assert received_infos[0].header.frame_id == 'front_ptz_camera_optical_frame'
        assert received_infos[0].width == 64 and received_infos[0].height == 48
        assert node.controller.is_streaming

        # unsubscribe -> stream should close after idle_shutdown_sec
        sub_node.destroy_subscription(img_sub)
        sub_node.destroy_subscription(info_sub)
        shutdown_deadline = time.monotonic() + 2.0
        while time.monotonic() < shutdown_deadline and node.controller.is_streaming:
            rclpy.spin_once(node, timeout_sec=0.05)
            rclpy.spin_once(sub_node, timeout_sec=0.05)
        assert not node.controller.is_streaming
    finally:
        if sub_node is not None:
            sub_node.destroy_node()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
