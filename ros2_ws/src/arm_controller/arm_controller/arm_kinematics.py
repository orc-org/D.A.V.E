"""Pure-Python kinematics, analytic/Jacobian IK, gravity feedforward, and keep-out checks."""

import math
from typing import Dict, List, Optional, Tuple
import numpy as np
from arm_controller.arm_config import ArmConfig, JointConfig


def _axis_angle_rot(axis: Tuple[float, float, float], angle_rad: float) -> np.ndarray:
    """Rodrigues 3x3 rotation matrix about unit local axis by angle_rad."""
    ux, uy, uz = axis
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    k = np.array([[0.0, -uz, uy], [uz, 0.0, -ux], [-uy, ux, 0.0]], dtype=np.float64)
    return np.eye(3, dtype=np.float64) + s * k + (1.0 - c) * (k @ k)


def _se3(xyz: Tuple[float, float, float], rot: Optional[np.ndarray] = None) -> np.ndarray:
    t = np.eye(4, dtype=np.float64)
    t[:3, 3] = xyz
    if rot is not None:
        t[:3, :3] = rot
    return t


class ArmKinematics:
    """Config-driven forward/inverse kinematics, gravity compensation, and keep-out safety."""

    def __init__(self, cfg: ArmConfig):
        self.cfg = cfg
        # precompute subtree descendants per joint so gravity sums work for arbitrary chains
        children: Dict[str, List[str]] = {'arm_base': []}
        for j in cfg.joints:
            children.setdefault(j.name, [])
            children.setdefault(j.parent, []).append(j.name)
        by_name = {j.name: j for j in cfg.joints}
        self._descendants: Dict[str, Tuple[JointConfig, ...]] = {}
        for j in cfg.joints:
            stack, desc = [j.name], []
            while stack:
                cur = stack.pop()
                desc.append(by_name[cur])
                stack.extend(children.get(cur, []))
            self._descendants[j.name] = tuple(desc)
        # primary reach pitch joints (2 for analytic planar IK) and optional level-wrist pitch joint
        self._ik_pitch = [j for j in cfg.joints if j.role == 'ik_pitch']
        self._wrist_pitch = [j for j in cfg.joints if j.role == 'wrist_pitch']
        # zero-pose planar link lengths and elevation angles measured from FK (l3 > 0 only when wrist_pitch is
        # configured). An angle is not 0 when the next joint sits above or below the link axis in the YAML
        t0 = self.forward_kinematics({})
        self._l1 = self._l2 = self._l3 = self._a1 = self._a2 = self._a3 = 0.0
        if len(self._ik_pitch) == 2:
            p1, p2, pt = t0[self._ik_pitch[0].name][:3, 3], t0[self._ik_pitch[1].name][:3, 3], t0['tool_tip'][:3, 3]
            self._l1, self._a1 = self._planar_link(p1, p2)
            if len(self._wrist_pitch) == 1:
                p3 = t0[self._wrist_pitch[0].name][:3, 3]
                (self._l2, self._a2), (self._l3, self._a3) = self._planar_link(p2, p3), self._planar_link(p3, pt)
            else:
                self._l2, self._a2 = self._planar_link(p2, pt)

    @staticmethod
    def _planar_link(p0: np.ndarray, p1: np.ndarray) -> Tuple[float, float]:
        """Return (length, elevation angle) of p0 -> p1 in the X-Z plane."""
        dx, dz = float(p1[0] - p0[0]), float(p1[2] - p0[2])
        return math.hypot(dx, dz), math.atan2(dz, dx)

    def clamp_joints(self, q_map: Dict[str, float]) -> Dict[str, float]:
        """Return a full joint-position dict clamped strictly to configured limits; NaN or inf raises ValueError."""
        bad = [n for n, v in q_map.items() if not math.isfinite(v)]
        if bad:  # min/max would quietly turn NaN into the upper limit and send the joint there
            raise ValueError(f'joint position is not a finite number: {bad}')
        return {j.name: max(j.min_pos, min(j.max_pos, float(q_map.get(j.name, 0.0)))) for j in self.cfg.joints}

    def forward_kinematics(self, q_map: Dict[str, float]) -> Dict[str, np.ndarray]:
        """Compute 4x4 SE(3) transforms in base_link frame for arm_base, all joints, and tool_tip."""
        tfs: Dict[str, np.ndarray] = {'arm_base': _se3(self.cfg.base_mount_xyz)}
        for j in self.cfg.joints:
            q = float(q_map.get(j.name, 0.0))
            local = (
                _se3(j.xyz, _axis_angle_rot(j.axis, q)) if j.joint_type == 'revolute'
                else _se3(tuple(j.xyz[i] + j.axis[i] * q for i in range(3)))
            )
            tfs[j.name] = tfs[j.parent] @ local
        tfs['tool_tip'] = tfs[self.cfg.tool_tip_parent] @ _se3(self.cfg.tool_tip_xyz)
        return tfs

    def tool_position(self, q_map: Dict[str, float]) -> Tuple[float, float, float]:
        """Return (x, y, z) of tool_tip in base_link frame (m)."""
        p = self.forward_kinematics(q_map)['tool_tip'][:3, 3]
        return (float(p[0]), float(p[1]), float(p[2]))

    def tool_pitch_rad(self, q_map: Dict[str, float]) -> float:
        """Return tool_tip pitch angle in base_link frame (+Y pitch: positive = down, negative = up)."""
        rot = self.forward_kinematics(q_map)['tool_tip'][:3, :3]
        # +X tool axis projects to [cos(pitch), 0, -sin(pitch)] regardless of wrist_roll about +X
        return math.atan2(-float(rot[2, 0]), float(rot[0, 0]))

    def solve_planar_ik(
        self, target_x: float, target_z: float, current_q: Optional[Dict[str, float]] = None,
        tool_pitch_rad: float = 0.0, elbow_up: bool = True,
    ) -> Tuple[Dict[str, float], bool]:
        """Solve exact analytic 2-pitch or 3-pitch planar IK in base_link (X, Z); fallback to Jacobian."""
        q = self.clamp_joints({} if current_q is None else current_q)  # full clamped copy preserving other joints
        if not all(map(math.isfinite, (target_x, target_z, tool_pitch_rad))):
            return q, False
        if len(self._ik_pitch) != 2 or self._l1 <= 1e-6 or self._l2 <= 1e-6:  # non-2-pitch chain falls back
            return self.solve_jacobian_ik((target_x, self.cfg.base_mount_xyz[1], target_z), q)
        j1, j2 = self._ik_pitch  # primary shoulder and elbow pitch joint configs
        p_sh = self.forward_kinematics(q)[j1.name][:3, 3]  # shoulder pivot (x, y, z) in base_link
        dx, dz = float(target_x) - float(p_sh[0]), float(target_z) - float(p_sh[2])  # target offset from shoulder
        has_w3 = len(self._wrist_pitch) == 1  # true if optional 3rd wrist_pitch joint is configured
        # for 3-pitch arms, back off from tool_tip to wrist_pitch pivot along desired claw pitch
        wx = dx - self._l3 * math.cos(self._a3 - tool_pitch_rad) if has_w3 else dx  # link-2 tip target X
        wz = dz - self._l3 * math.sin(self._a3 - tool_pitch_rad) if has_w3 else dz  # link-2 tip target Z
        r = math.hypot(wx, wz)  # straight-line distance from shoulder to link-2 target
        r_min, r_max = abs(self._l1 - self._l2) + 1e-3, (self._l1 + self._l2) - 1e-3  # reachable annulus bounds
        clamped = (r < r_min) or (r > r_max)  # flag when target lies outside reachable ring
        r_eff = max(r_min, min(r_max, r))  # clamped radial distance inside reachable ring
        wx, wz = (wx * (r_eff / r), wz * (r_eff / r)) if r > 1e-9 else (r_eff, 0.0)  # project target onto ring
        # solve in elevation angles (a = -q, positive up) via law of cosines, then flip back to +Y pitch
        cos_a2 = max(-1.0, min(1.0, (r_eff ** 2 - self._l1 ** 2 - self._l2 ** 2) / (2.0 * self._l1 * self._l2)))
        a2 = -math.acos(cos_a2) if elbow_up else math.acos(cos_a2)  # elbow bend (- bends down for elbow-up)
        a1 = math.atan2(wz, wx) - math.atan2(self._l2 * math.sin(a2), self._l1 + self._l2 * math.cos(a2))  # shoulder bend
        # elevation relative to the zero pose, negated -> ROS +Y pitch (+ down, - up)
        raw_sol = {j1.name: self._a1 - a1, j2.name: self._a2 - self._a1 - a2}
        if has_w3:  # set wrist_pitch so total pitch q1 + q2 + q3 equals tool_pitch_rad
            raw_sol[self._wrist_pitch[0].name] = float(tool_pitch_rad) - raw_sol[j1.name] - raw_sol[j2.name]
        in_limits = True  # tracks whether every solved joint stayed within configured limits
        for name, val in raw_sol.items():
            jc = self.cfg.joint_by_name(name)  # fetch joint limits for this solved joint
            cval = max(jc.min_pos, min(jc.max_pos, val))  # clamp solved angle to [min_pos, max_pos]
            in_limits = in_limits and abs(cval - val) <= 1e-4  # mark false if clamping altered angle
            q[name] = cval  # write clamped angle into returned joint map
        return q, (not clamped) and in_limits  # reached is true only if in reach and inside limits

    def solve_jacobian_ik(
        self, target_xyz: Tuple[float, float, float], current_q: Optional[Dict[str, float]] = None,
        max_iters: int = 30, damping: float = 0.05, tol_m: float = 1e-3,
    ) -> Tuple[Dict[str, float], bool]:
        """Damped least-squares numeric IK fallback over reach joints for arbitrary arm topologies."""
        q = self.clamp_joints({} if current_q is None else current_q)  # starting pose clamped to limits
        active = [j for j in self.cfg.joints if j.joint_type == 'revolute' and j.role in ('ik_pitch', 'wrist_pitch')]
        if not active:  # nothing movable to solve with
            return q, False
        target, eps = np.asarray(target_xyz, dtype=np.float64), 1e-4  # 3D goal array and finite-diff step (rad)
        for _ in range(max_iters):
            pos = np.asarray(self.tool_position(q), dtype=np.float64)  # current tool_tip (x, y, z)
            err = target - pos  # 3D position error vector toward goal
            if float(np.linalg.norm(err)) <= tol_m:  # converged within position tolerance
                return q, True
            jac = np.zeros((3, len(active)), dtype=np.float64)  # 3xN Jacobian: d(tip_xyz) / d(joint_q)
            for idx, j in enumerate(active):
                q_p = dict(q)  # copy current pose to perturb one joint at a time
                q_p[j.name] = q[j.name] + eps  # nudge joint by tiny eps radians
                jac[:, idx] = (np.asarray(self.tool_position(q_p)) - pos) / eps  # numerical partial derivative col
            # damped pseudoinverse J^T (J J^T + lambda^2 I)^-1 e stays stable near singularities
            dq = jac.T @ np.linalg.solve(jac @ jac.T + (damping ** 2) * np.eye(3), err)  # joint angle step (rad)
            for idx, j in enumerate(active):
                q[j.name] = max(j.min_pos, min(j.max_pos, q[j.name] + max(-0.25, min(0.25, float(dq[idx])))))  # step & clamp
        return q, float(np.linalg.norm(target - np.asarray(self.tool_position(q)))) <= tol_m  # final convergence check

    def gravity_torques(self, q_map: Dict[str, float], g: float = 9.81) -> Dict[str, float]:
        """Compute static gravity-compensation feedforward torque t_ff (N*m) per revolute joint."""
        tfs = self.forward_kinematics(q_map)
        com = {j.name: (tfs[j.name] @ np.array([j.link_com_x_m, 0.0, 0.0, 1.0]))[:3] for j in self.cfg.joints if j.link_mass_kg > 0.0} # center of mass
        g_vec, torques = np.array([0.0, 0.0, -float(g)], dtype=np.float64), {}
        for j in self.cfg.joints:
            if j.joint_type != 'revolute':
                continue
            pivot, axis_w = tfs[j.name][:3, 3], tfs[j.name][:3, :3] @ np.asarray(j.axis, dtype=np.float64)
            tau_g = sum(float(np.dot(np.cross(com[d.name] - pivot, d.link_mass_kg * g_vec), axis_w))
                        for d in self._descendants[j.name] if d.link_mass_kg > 0.0)
            # motor feedforward opposes gravity torque, clamped to configured torque ceiling
            torques[j.name] = max(-j.max_torque_nm, min(j.max_torque_nm, -tau_g))
        return torques

    def check_keepout(self, q_map: Dict[str, float]) -> Optional[str]:
        """Return collided keep-out box name if any arm segment or tool enters a keep-out box."""
        return next(iter(self.keepout_depths(q_map)), None)

    def keepout_depths(self, q_map: Dict[str, float], spacing_m: float = 0.01) -> Dict[str, float]:
        """Return how deep (m, to the nearest face) the arm is inside each keep-out box it touches."""
        depths: Dict[str, float] = {}
        if not self.cfg.keepout_boxes:
            return depths
        tfs = self.forward_kinematics(q_map)
        pairs = [(tfs[j.parent][:3, 3], tfs[j.name][:3, 3]) for j in self.cfg.joints]
        pairs.append((tfs[self.cfg.tool_tip_parent][:3, 3], tfs['tool_tip'][:3, 3]))
        links, start = [], 0.2  # the first link starts 20% out, so the mount on the chassis edge is not a collision
        for p0, p1 in pairs:
            length = float(np.linalg.norm(p1 - p0))
            if length <= 1e-4:
                continue
            t = np.linspace(start, 1.0, max(2, math.ceil(length / spacing_m) + 1))[:, None]
            links.append((1.0 - t) * p0 + t * p1)
            start = 0.0
        pts = np.vstack(links)
        for box in self.cfg.keepout_boxes:
            depth = float(np.minimum(pts - box.min_xyz, np.asarray(box.max_xyz) - pts).min(axis=1).max())
            if depth >= 0.0:
                depths[box.name] = depth
        return depths
