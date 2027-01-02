"""YAML camera config loader, GStreamer pipeline builder, and CameraInfo intrinsics helper."""

from dataclasses import dataclass
import math
import os
from pathlib import Path
import re
import subprocess
from typing import Dict, List, Optional, Tuple
import yaml


_ENV_DEFAULT_PATTERN = re.compile(r'\$\{([A-Za-z_][A-Za-z0-9_]*)(?::-([^}]*))?\}')
_VALID_SOURCE_TYPES = ('rtsp', 'v4l2')
_VALID_CODECS = ('h264', 'h265')
_VALID_DECODERS = ('auto', 'nvdec', 'cpu')
_VALID_RTSP_TRANSPORTS = ('tcp', 'udp')


@dataclass(frozen=True)
class CameraSpec:
    """Resolved runtime specification for one rover camera from cameras.yaml."""

    name: str
    source_type: str
    codec: str
    stream_profile: str
    rtsp_main_url: str
    rtsp_sub_url: str
    device: str
    use_mjpeg: bool
    optical_frame: str
    image_topic: str
    camera_info_topic: str
    width: int
    height: int
    fps: int
    hfov_deg: float
    rtsp_transport: str
    rtsp_latency_ms: int
    idle_shutdown_sec: float
    reconnect_delay_sec: float
    camera_matrix: Optional[Tuple[float, ...]] = None
    distortion_coefficients: Optional[Tuple[float, ...]] = None

    def active_rtsp_url(self, profile_override: str = '') -> str:
        """Return main or sub RTSP URL using optional profile override."""
        selected_profile = (profile_override or self.stream_profile).strip().lower()
        if selected_profile == 'main':
            return self.rtsp_main_url
        if selected_profile == 'sub':
            return self.rtsp_sub_url
        raise ValueError(f"unsupported stream_profile '{selected_profile}' (expected 'main' or 'sub')")


def expand_env_vars(raw_text: str, env: Optional[Dict[str, str]] = None) -> str:
    """Expand ${VAR:-default} placeholders using environment variables without storing secrets in YAML."""
    lookup = os.environ if env is None else env

    def _replace(match: re.Match) -> str:
        var_name = match.group(1)
        default_value = match.group(2) if match.group(2) is not None else ''
        return lookup.get(var_name, default_value)

    return _ENV_DEFAULT_PATTERN.sub(_replace, str(raw_text))


def default_cameras_yaml_path() -> Path:
    """Locate cameras.yaml via ament package share, falling back to repository source tree."""
    try:
        from ament_index_python.packages import get_package_share_directory
        share_candidate = Path(get_package_share_directory('rover_video_streamer')) / 'config' / 'cameras.yaml'
        if share_candidate.is_file():
            return share_candidate
    except Exception:
        pass
    return Path(__file__).resolve().parent.parent / 'config' / 'cameras.yaml'


def load_camera_spec(
    camera_name: str,
    config_path: Optional[str] = None,
    env: Optional[Dict[str, str]] = None,
) -> CameraSpec:
    """Load and validate a single CameraSpec from cameras.yaml."""
    yaml_path = Path(config_path) if config_path else default_cameras_yaml_path()
    with open(yaml_path, encoding='utf-8') as yaml_file:
        raw_cfg = yaml.safe_load(yaml_file) or {}

    defaults = raw_cfg.get('defaults', {}) or {}
    cameras = raw_cfg.get('cameras', {}) or {}
    if camera_name not in cameras:
        available = ', '.join(sorted(cameras.keys()))
        raise KeyError(f"camera '{camera_name}' not found in {yaml_path} (available: {available})")

    entry = dict(defaults)
    entry.update(cameras[camera_name] or {})

    source_type = str(entry.get('source_type', 'rtsp')).strip().lower()
    if source_type not in _VALID_SOURCE_TYPES:
        raise ValueError(f"camera '{camera_name}' has invalid source_type '{source_type}'")

    codec = str(entry.get('codec', 'h264')).strip().lower()
    if codec not in _VALID_CODECS:
        raise ValueError(f"camera '{camera_name}' has invalid codec '{codec}'")

    rtsp_transport = str(entry.get('rtsp_transport', 'tcp')).strip().lower()
    if rtsp_transport not in _VALID_RTSP_TRANSPORTS:
        raise ValueError(f"camera '{camera_name}' has invalid rtsp_transport '{rtsp_transport}'")

    raw_matrix = entry.get('camera_matrix')
    camera_matrix = tuple(float(val) for val in raw_matrix) if raw_matrix is not None else None
    if camera_matrix is not None and len(camera_matrix) != 9:
        raise ValueError(f"camera '{camera_name}' camera_matrix must have 9 elements, got {len(camera_matrix)}")

    raw_dist = entry.get('distortion_coefficients')
    distortion_coefficients = tuple(float(val) for val in raw_dist) if raw_dist is not None else None

    return CameraSpec(
        name=camera_name,
        source_type=source_type,
        codec=codec,
        stream_profile=str(entry.get('stream_profile', 'sub')).strip().lower(),
        rtsp_main_url=expand_env_vars(entry.get('rtsp_main_url', ''), env=env),
        rtsp_sub_url=expand_env_vars(entry.get('rtsp_sub_url', ''), env=env),
        device=expand_env_vars(entry.get('device', '/dev/video0'), env=env),
        use_mjpeg=bool(entry.get('use_mjpeg', True)),
        optical_frame=str(entry['optical_frame']),
        image_topic=str(entry['image_topic']),
        camera_info_topic=str(entry['camera_info_topic']),
        width=int(entry.get('width', 640)),
        height=int(entry.get('height', 480)),
        fps=int(entry.get('fps', 15)),
        hfov_deg=float(entry.get('hfov_deg', 90.0)),
        rtsp_transport=rtsp_transport,
        rtsp_latency_ms=max(0, int(entry.get('rtsp_latency_ms', 50))),
        idle_shutdown_sec=max(0.0, float(entry.get('idle_shutdown_sec', 3.0))),
        reconnect_delay_sec=max(0.1, float(entry.get('reconnect_delay_sec', 2.0))),
        camera_matrix=camera_matrix,
        distortion_coefficients=distortion_coefficients,
    )


def has_jetson_nvdec() -> bool:
    """Return True when GStreamer's Jetson hardware NVDEC element (nvv4l2decoder) is installed."""
    try:
        result = subprocess.run(
            ['gst-inspect-1.0', 'nvv4l2decoder'],
            capture_output=True,
            check=False,
            timeout=2.0,
        )
        return result.returncode == 0
    except Exception:
        return False


def build_gstreamer_pipeline(
    camera_spec: CameraSpec,
    decoder: str = 'auto',
    stream_profile: str = '',
    nvdec_available: Optional[bool] = None,
) -> str:
    """Build a low-latency GStreamer capture pipeline returning BGR frames to OpenCV appsink."""
    decoder_mode = decoder.strip().lower()
    if decoder_mode not in _VALID_DECODERS:
        raise ValueError(f"unsupported decoder '{decoder_mode}' (expected one of {_VALID_DECODERS})")

    if camera_spec.source_type == 'v4l2':
        if camera_spec.use_mjpeg:
            return (
                f"v4l2src device={camera_spec.device} ! "
                f"image/jpeg, width={camera_spec.width}, height={camera_spec.height}, "
                f"framerate={camera_spec.fps}/1 ! "
                f"jpegdec ! videoconvert ! video/x-raw, format=BGR ! "
                f"appsink drop=true max-buffers=1 sync=false"
            )
        return (
            f"v4l2src device={camera_spec.device} ! "
            f"video/x-raw, width={camera_spec.width}, height={camera_spec.height}, "
            f"framerate={camera_spec.fps}/1 ! "
            f"videoconvert ! video/x-raw, format=BGR ! "
            f"appsink drop=true max-buffers=1 sync=false"
        )

    rtsp_url = camera_spec.active_rtsp_url(stream_profile)
    if not rtsp_url:
        raise ValueError(f"camera '{camera_spec.name}' has an empty RTSP URL")

    depay = 'rtph264depay ! h264parse' if camera_spec.codec == 'h264' else 'rtph265depay ! h265parse'
    use_nvdec = (
        (has_jetson_nvdec() if nvdec_available is None else bool(nvdec_available))
        if decoder_mode == 'auto'
        else (decoder_mode == 'nvdec')
    )
    if use_nvdec:
        decode_stage = 'nvv4l2decoder ! nvvidconv ! video/x-raw, format=BGRx ! videoconvert'
    else:
        cpu_dec = 'avdec_h264' if camera_spec.codec == 'h264' else 'avdec_h265'
        decode_stage = f'{cpu_dec} ! videoconvert'

    return (
        f"rtspsrc location={rtsp_url} protocols={camera_spec.rtsp_transport} "
        f"latency={camera_spec.rtsp_latency_ms} tcp-timeout=5000000 drop-on-latency=true ! "
        f"{depay} ! {decode_stage} ! video/x-raw, format=BGR ! "
        f"appsink drop=true max-buffers=1 sync=false"
    )


def compute_camera_info_arrays(
    camera_spec: CameraSpec,
    frame_width: Optional[int] = None,
    frame_height: Optional[int] = None,
) -> Dict[str, List[float]]:
    """Compute K, D, R, and P arrays from calibrated YAML or ideal pinhole HFOV approximation."""
    width = int(frame_width or camera_spec.width)
    height = int(frame_height or camera_spec.height)

    if camera_spec.camera_matrix is not None:
        k_matrix = list(camera_spec.camera_matrix)
    else:
        # ideal pinhole focal length fx = fy = width / (2 * tan(hfov / 2))
        hfov_rad = math.radians(max(1.0, min(175.0, camera_spec.hfov_deg)))
        focal_length_px = width / (2.0 * math.tan(hfov_rad / 2.0))
        principal_x = width / 2.0
        principal_y = height / 2.0
        k_matrix = [
            focal_length_px, 0.0, principal_x,
            0.0, focal_length_px, principal_y,
            0.0, 0.0, 1.0,
        ]

    d_coeffs = list(camera_spec.distortion_coefficients) if camera_spec.distortion_coefficients is not None else [0.0, 0.0, 0.0, 0.0, 0.0]
    r_matrix = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    p_matrix = [
        k_matrix[0], k_matrix[1], k_matrix[2], 0.0,
        k_matrix[3], k_matrix[4], k_matrix[5], 0.0,
        k_matrix[6], k_matrix[7], k_matrix[8], 0.0,
    ]
    return {'k': k_matrix, 'd': d_coeffs, 'r': r_matrix, 'p': p_matrix}
