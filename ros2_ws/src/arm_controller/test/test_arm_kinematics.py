"""Unit tests for arm_config schema validation and ArmKinematics solvers."""

import copy
import math
import time
import pytest
import yaml
from arm_controller.arm_config import default_arm_config_path, load_arm_config, parse_arm_config
from arm_controller.arm_kinematics import ArmKinematics


def _raw_default_yaml():
    with open(default_arm_config_path(), 'r', encoding='utf-8') as fh:
        return yaml.safe_load(fh)


def test_load_default_config_and_presets():
    cfg = load_arm_config()
    assert [j.name for j in cfg.joints] == ['shoulder_pitch', 'elbow_pitch', 'wrist_roll', 'gripper']
    assert math.isclose(cfg.presets['stowed']['shoulder_pitch'], math.radians(-80.0), abs_tol=1e-6)
    assert math.isclose(cfg.presets['ready']['gripper'], 0.05, abs_tol=1e-6)


@pytest.mark.parametrize('mutator', [
    lambda d: d['joints'].append(copy.deepcopy(d['joints'][0])),  # duplicate name
    lambda d: d['joints'][1].__setitem__('parent', 'missing_joint'),  # unknown parent
    lambda d: d['joints'][0].__setitem__('limits_deg', [10.0, -10.0]),  # min >= max
    lambda d: d['presets']['stowed'].__setitem__('ghost_joint', 0.0),  # unknown preset joint
    lambda d: d['presets']['stowed'].__setitem__('shoulder_pitch', 120.0),  # out of limits
])
def test_config_validation_rejects_invalid_inputs(mutator):
    raw = _raw_default_yaml()
    mutator(raw)
    with pytest.raises(ValueError):
        parse_arm_config(raw)


def test_2pitch_fk_ik_roundtrip_and_boundary_clamp():
    kin = ArmKinematics(load_arm_config())
    q_ref = {'shoulder_pitch': math.radians(-50.0), 'elbow_pitch': math.radians(70.0), 'wrist_roll': 0.4}
    tx, _, tz = kin.tool_position(q_ref)
    q_sol, reached = kin.solve_planar_ik(tx, tz, current_q=q_ref, elbow_up=True)
    sx, _, sz = kin.tool_position(q_sol)
    assert reached and q_sol['shoulder_pitch'] < 0.0 and q_sol['elbow_pitch'] > 0.0 and math.hypot(sx - tx, sz - tz) < 1e-4
    q_far, far_reached = kin.solve_planar_ik(5.0, 2.0, current_q=q_ref)
    assert (not far_reached) and all(math.isfinite(v) for v in q_far.values())


def test_3pitch_config_keeps_claw_level_via_yaml_only():
    raw = _raw_default_yaml()
    # insert optional wrist_pitch between elbow_pitch and wrist_roll (zero code changes)
    raw['joints'].insert(2, {
        'name': 'wrist_pitch', 'role': 'wrist_pitch', 'type': 'revolute', 'parent': 'elbow_pitch',
        'xyz': [0.40, 0.0, 0.0], 'axis': [0.0, 1.0, 0.0], 'limits_deg': [-90.0, 90.0],
        'max_vel_rad_s': 1.0, 'max_torque_nm': 6.0, 'link_mass_kg': 0.4, 'link_com_x_m': 0.07,
        'driver': {'type': 'cubemars_mit', 'can_bus': 'can0', 'can_id': 4},
    })
    raw['joints'][3]['parent'], raw['joints'][3]['xyz'] = 'wrist_pitch', [0.0, 0.0, 0.0]
    kin = ArmKinematics(parse_arm_config(raw))
    for desired_deg in (0.0, 25.0):
        desired = math.radians(desired_deg)
        q_sol, reached = kin.solve_planar_ik(1.05, 0.35, tool_pitch_rad=desired, elbow_up=True)
        sx, _, sz = kin.tool_position(q_sol)
        assert reached and math.hypot(sx - 1.05, sz - 0.35) < 1e-4 and math.isclose(kin.tool_pitch_rad(q_sol), desired, abs_tol=1e-4)


@pytest.mark.parametrize('wrist', [False, True])
def test_ik_is_exact_when_joints_are_not_in_line(wrist):
    raw = _raw_default_yaml()
    raw['joints'][1]['xyz'] = [0.45, 0.02, 0.05]  # elbow 5 cm above and 2 cm beside the shoulder axis
    raw['joints'][2]['xyz'] = [0.40, 0.0, -0.03]
    if wrist:
        raw['joints'][2].update(role='wrist_pitch', axis=[0.0, 1.0, 0.0])
        raw['tool_tip']['xyz'] = [0.14, 0.0, 0.02]
    kin = ArmKinematics(parse_arm_config(raw))
    solved = 0
    for x in (0.7, 0.8, 0.9, 1.0, 1.1):
        for z in (0.0, 0.2, 0.4, 0.6):
            q, reached = kin.solve_planar_ik(x, z, tool_pitch_rad=0.3)
            if not reached:
                continue
            solved += 1
            sx, _, sz = kin.tool_position(q)
            assert math.hypot(sx - x, sz - z) < 1e-6
            assert not wrist or math.isclose(kin.tool_pitch_rad(q), 0.3, abs_tol=1e-6)
    assert solved >= 10


def test_nan_never_becomes_a_joint_angle():
    kin = ArmKinematics(load_arm_config())
    q_ref = dict(kin.cfg.presets['ready'])
    for target in ((math.nan, 0.3), (0.9, math.inf)):
        q, reached = kin.solve_planar_ik(*target, current_q=q_ref)
        assert not reached and q == q_ref
    with pytest.raises(ValueError):
        kin.clamp_joints({'shoulder_pitch': math.nan})


def test_jacobian_ik_fallback_converges():
    raw = _raw_default_yaml()
    raw['joints'][1]['role'] = 'wrist_pitch'  # forces damped Jacobian solver path
    kin = ArmKinematics(parse_arm_config(raw))
    tx, _, tz = kin.tool_position({'shoulder_pitch': math.radians(-40.0), 'elbow_pitch': math.radians(60.0)})
    q_sol, reached = kin.solve_planar_ik(tx, tz, current_q={'shoulder_pitch': -0.2, 'elbow_pitch': 0.3})
    sx, _, sz = kin.tool_position(q_sol)
    assert reached and math.hypot(sx - tx, sz - tz) < 2e-3


def test_gravity_torques_horizontal_and_vertical():
    kin = ArmKinematics(load_arm_config())
    # outstretched horizontal (+X): gravity pulls +Y (down), so holding t_ff must be negative
    tau_h = kin.gravity_torques({'shoulder_pitch': 0.0, 'elbow_pitch': 0.0}, g=9.81)
    assert math.isclose(tau_h['shoulder_pitch'], -9.81 * (1.4 * 0.22 + 1.0 * 0.65 + 0.35 * 0.92), rel_tol=1e-4)
    assert math.isclose(tau_h['elbow_pitch'], -9.81 * (1.0 * 0.20 + 0.35 * 0.47), rel_tol=1e-4)
    # straight vertical up (-90 deg): zero horizontal moment arm -> ~0 N*m
    tau_u = kin.gravity_torques({'shoulder_pitch': -math.pi / 2.0, 'elbow_pitch': 0.0}, g=9.81)
    assert abs(tau_u['shoulder_pitch']) < 1e-4 and abs(tau_u['elbow_pitch']) < 1e-4


def test_keepout_does_not_miss_a_link_that_clips_a_box():
    kin = ArmKinematics(load_arm_config())
    clipped = [
        q for sh in range(-115, 26, 2) for el in range(-15, 146, 2)
        if kin.keepout_depths(q := {'shoulder_pitch': math.radians(sh), 'elbow_pitch': math.radians(el)}, spacing_m=0.001)
    ]
    missed = [q for q in clipped if kin.check_keepout(q) is None]
    assert len(clipped) > 20
    # 1 cm between the points can only skip a corner shallower than 5 mm
    assert all(max(kin.keepout_depths(q, spacing_m=0.001).values()) < 0.005 for q in missed)


def test_keepout_clears_presets_and_detects_collisions():
    cfg = load_arm_config()
    kin = ArmKinematics(cfg)
    for name, q_preset in cfg.presets.items():
        assert kin.check_keepout(q_preset) is None, f'preset {name} hit keep-out'
    assert kin.check_keepout({'shoulder_pitch': math.radians(25.0), 'elbow_pitch': math.radians(145.0)}) == 'chassis'
    assert kin.check_keepout({'shoulder_pitch': math.radians(-145.0), 'elbow_pitch': math.radians(15.0)}) == 'lidar'


def test_solver_cycle_fits_the_control_period():
    kin = ArmKinematics(load_arm_config())
    q = kin.cfg.presets['ready']
    cycles = []
    for _ in range(100):
        t0 = time.perf_counter()
        q_sol, _ = kin.solve_planar_ik(0.95, 0.35, current_q=q)
        kin.gravity_torques(q_sol)
        kin.check_keepout(q_sol)
        cycles.append(time.perf_counter() - t0)
    # arm_coordinator runs at 50 Hz; the fastest cycle doesn't depend on what else the PC is doing
    assert min(cycles) < 0.25 / 50.0
