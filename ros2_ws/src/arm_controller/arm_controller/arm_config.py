"""Single-source YAML configuration loader and validator for the modular robotic arm."""

from dataclasses import dataclass, field
import math
import os
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple
import yaml

VALID_ROLES = ('ik_pitch', 'wrist_pitch', 'wrist_roll', 'gripper', 'auxiliary')
VALID_TYPES = ('revolute', 'prismatic')


@dataclass(frozen=True)
class KeepoutBox:
    """Axis-aligned keep-out volume in base_link frame (m)."""
    name: str
    min_xyz: Tuple[float, float, float]
    max_xyz: Tuple[float, float, float]


@dataclass(frozen=True)
class JointConfig:
    """Kinematic, safety, inertial, and actuator config for one arm joint."""
    name: str
    role: str
    joint_type: str  # 'revolute' (rad) or 'prismatic' (m)
    parent: str
    xyz: Tuple[float, float, float]  # offset from parent joint frame (m)
    axis: Tuple[float, float, float]  # unit local rotation or translation axis
    min_pos: float  # lower limit (rad or m)
    max_pos: float  # upper limit (rad or m)
    max_vel: float  # speed ceiling (rad/s or m/s)
    max_torque_nm: float  # torque/effort ceiling (N*m)
    link_mass_kg: float  # child link mass after this joint (kg)
    link_com_x_m: float  # child link CoM distance along local +X (m)
    driver: Dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class ArmConfig:
    """Validated arm configuration shared across Jetson ROS nodes and BeagleBone daemon."""
    network: Dict[str, Any]
    base_mount_parent: str
    base_mount_xyz: Tuple[float, float, float]
    joints: Tuple[JointConfig, ...]
    tool_tip_parent: str
    tool_tip_xyz: Tuple[float, float, float]
    keepout_boxes: Tuple[KeepoutBox, ...]
    presets: Dict[str, Dict[str, float]]  # joint name -> target (rad or m)
    max_temp_c: float = 75.0
    max_tilt_hold_deg: float = 38.0
    feedback_timeout_s: float = 0.5  # arm_coordinator drops its goal after this long without a tracking arm
    mobile_manipulation: Dict[str, Any] = field(default_factory=dict)

    def joint_by_name(self, name: str) -> JointConfig:
        for j in self.joints:
            if j.name == name:
                return j
        raise KeyError(f'unknown joint: {name}')


def _vec3(raw, label: str) -> Tuple[float, float, float]:
    if not isinstance(raw, (list, tuple)) or len(raw) != 3 or not all(math.isfinite(float(v)) for v in raw):
        raise ValueError(f'{label} must be a 3-element finite vector')
    return (float(raw[0]), float(raw[1]), float(raw[2]))


def parse_arm_config(raw: Dict[str, Any]) -> ArmConfig:
    """Validate a parsed YAML dictionary and return an immutable ArmConfig."""
    if not isinstance(raw, dict) or not (raw.get('joints') or []):
        raise ValueError('arm config must be a YAML mapping with at least one joint')
    mount = raw.get('base_mount', {})
    mount_xyz = _vec3(mount.get('xyz', [0.0, 0.0, 0.0]), 'base_mount.xyz')
    seen, joints, by_name = {'arm_base'}, [], {}
    for e in raw['joints']:
        name, parent = str(e['name']), str(e['parent'])
        role, jtype = str(e.get('role', 'auxiliary')), str(e.get('type', 'revolute'))
        if name in seen or parent not in seen or role not in VALID_ROLES or jtype not in VALID_TYPES:
            raise ValueError(f'joint {name}: duplicate name, missing parent {parent!r}, or bad role/type')
        xyz = _vec3(e.get('xyz', [0.0, 0.0, 0.0]), f'{name}.xyz')
        ax = _vec3(e.get('axis', [0.0, 1.0, 0.0]), f'{name}.axis')
        ax_norm = math.sqrt(sum(c * c for c in ax))
        if ax_norm < 1e-6:
            raise ValueError(f'joint {name}: axis cannot be zero vector')
        axis = tuple(c / ax_norm for c in ax)
        if jtype == 'revolute':
            lo, hi = e['limits_deg']
            min_pos, max_pos, max_vel = math.radians(float(lo)), math.radians(float(hi)), float(e.get('max_vel_rad_s', 0.5))
        else:
            lo, hi = e['limits_m']
            min_pos, max_pos, max_vel = float(lo), float(hi), float(e.get('max_vel_m_s', 0.05))
        driver = dict(e.get('driver') or {})
        if min_pos >= max_pos or max_vel <= 0.0 or not driver.get('type'):
            raise ValueError(f'joint {name}: invalid limits, max_vel, or missing driver.type')
        jc = JointConfig(
            name=name, role=role, joint_type=jtype, parent=parent, xyz=xyz, axis=axis,
            min_pos=min_pos, max_pos=max_pos, max_vel=max_vel,
            max_torque_nm=float(e.get('max_torque_nm', 10.0)),
            link_mass_kg=max(0.0, float(e.get('link_mass_kg', 0.0))),
            link_com_x_m=float(e.get('link_com_x_m', 0.0)), driver=driver,
        )
        joints.append(jc)
        by_name[name] = jc
        seen.add(name)

    tip = raw.get('tool_tip', {})
    tip_parent = str(tip.get('parent', joints[-1].name))
    if tip_parent not in seen:
        raise ValueError(f'tool_tip parent {tip_parent!r} is not a defined joint')
    safety = raw.get('safety', {})
    boxes: List[KeepoutBox] = []
    for b in safety.get('keepout_boxes', []):
        bmin, bmax = _vec3(b['min'], f"keepout.{b['name']}.min"), _vec3(b['max'], f"keepout.{b['name']}.max")
        if any(lo >= hi for lo, hi in zip(bmin, bmax)):
            raise ValueError(f"keepout box {b['name']!r}: min must be < max on all axes")
        boxes.append(KeepoutBox(name=str(b['name']), min_xyz=bmin, max_xyz=bmax))

    # convert revolute preset angles from degrees -> radians and verify joint limits
    presets: Dict[str, Dict[str, float]] = {}
    for pname, pvals in (raw.get('presets') or {}).items():
        converted: Dict[str, float] = {}
        for jname, val in pvals.items():
            if jname not in by_name:
                raise ValueError(f'preset {pname!r} references unknown joint {jname!r}')
            jc = by_name[jname]
            pos = math.radians(float(val)) if jc.joint_type == 'revolute' else float(val)
            if not (jc.min_pos - 1e-6 <= pos <= jc.max_pos + 1e-6):
                raise ValueError(f'preset {pname!r} joint {jname!r} value {val} outside limits')
            converted[jname] = pos
        presets[str(pname)] = converted

    return ArmConfig(
        network=dict(raw.get('network') or {}), base_mount_parent=str(mount.get('parent', 'base_link')),
        base_mount_xyz=mount_xyz, joints=tuple(joints), tool_tip_parent=tip_parent,
        tool_tip_xyz=_vec3(tip.get('xyz', [0.0, 0.0, 0.0]), 'tool_tip.xyz'),
        keepout_boxes=tuple(boxes), presets=presets,
        max_temp_c=float(safety.get('max_temp_c', 75.0)),
        max_tilt_hold_deg=float(safety.get('max_tilt_hold_deg', 38.0)),
        feedback_timeout_s=float(safety.get('feedback_timeout_ms', 500)) * 1e-3,
        mobile_manipulation=dict(raw.get('mobile_manipulation') or {}),
    )


def default_arm_config_path() -> Path:
    """Resolve config/arm_config.yaml from rover_description package share or local source tree."""
    try:
        from ament_index_python.packages import get_package_share_directory
        installed = Path(get_package_share_directory('rover_description')) / 'config' / 'arm_config.yaml'
        if installed.is_file():
            return installed
    except Exception:
        pass
    return Path(__file__).resolve().parents[2] / 'rover_description' / 'config' / 'arm_config.yaml'


def load_arm_config(path: Optional[os.PathLike] = None) -> ArmConfig:
    """Load and validate ArmConfig from explicit path or canonical arm_config.yaml."""
    with open(default_arm_config_path() if path is None else Path(path), 'r', encoding='utf-8') as fh:
        return parse_arm_config(yaml.safe_load(fh))
