"""离线接触试验。前五轴给定运动，夹爪和两个自由块只由 MuJoCo 推进。"""

from dataclasses import dataclass
import json
from math import sqrt
from pathlib import Path

import mujoco as mj
import numpy as np

from ..core.kinematics import MOTORS
from .contacts import finger_kind
from .jaw_drive import JawDrive

DATA = Path(__file__).parent / "data"
JAW = json.loads((DATA / "empty_jaw_20261220.json").read_text())
DRIVE = JawDrive(**json.loads((DATA / "jaw_drive_20261220.json").read_text())["drive"])


def jaw_rad(tick):
    """允许未触物的驱动目标越过拟合区间，实际轴角另行标记外推。"""
    return np.deg2rad(JAW["angle_at_1800_deg"] + JAW["slope_deg_per_tick"]*(tick-1800))


def equivalent_tick(rad):
    return 1800 + (np.rad2deg(rad)-JAW["angle_at_1800_deg"]) / JAW["slope_deg_per_tick"]


@dataclass(frozen=True)
class ContactModel:
    """用于比较的有效参数。力矩上限单位 N·m，刚度 N·m/rad，不解释原始负载寄存器。"""
    stiffness: float = 8.
    friction: float = 1.
    margin_mm: float = 0.
    solref_ms: float = 4.
    torque_nm: float = .5
    arm_inertia: float = 1000.
    mass_g: float = 20.

    def apply(self, model, data, dt):
        values = np.asarray([self.stiffness, self.friction, self.solref_ms, self.torque_nm,
                             self.arm_inertia, self.mass_g, dt])
        if (not np.isfinite(values).all() or np.min(values) <= 0 or self.solref_ms < 2000*dt
                or not 0 <= self.margin_mm <= 3):
            raise ValueError("Invalid dynamics or solref shorter than two physics steps")
        names = tuple(model.joint(i).name for i in range(model.njnt))
        if (names != (*MOTORS, "blue_cube_free", "green_cube_free") or model.nv != 18 or
                tuple(model.actuator(i).name for i in range(model.nu)) != MOTORS or
                model.opt.cone != mj.mjtCone.mjCONE_ELLIPTIC or model.neq):
            raise ValueError("Expected Task 2 arm, two free cubes and elliptic contact cones")
        model.opt.timestep = dt
        model.opt.iterations = 40
        # 每步重放编码器位姿与速度。大惯量减少外力在单个子步内对规定臂姿的影响。
        model.dof_armature[:5] = self.arm_inertia
        # 已在空载参考轨迹中计入滞后与死区，不重复使用原模型的轴阻尼和静摩擦。
        model.dof_armature[5] = .00005
        model.dof_damping[5] = model.dof_frictionloss[5] = 0.
        model.actuator_forcerange[5] = [-self.torque_nm, self.torque_nm]
        model.actuator_gainprm[5, 0] = self.stiffness
        for i in range(model.ngeom):
            geom = model.geom(i)
            if finger_kind(model, geom) and (geom.contype[0] or geom.conaffinity[0]):
                # 现有夹指优先级高于块体，使用夹指摩擦系数，不取两者较大值。
                model.geom_friction[i, 0] = self.friction
                model.geom_margin[i] = self.margin_mm/1000
                model.geom_solref[i, 0] = self.solref_ms/1000
            elif geom.name in ("table", "riser", "blue_cube_geom", "green_cube_geom"):
                model.geom_solref[i, 0] = self.solref_ms/1000
        for name in ("blue_cube", "green_cube"):
            body = model.body(name)
            body.inertia[:] *= (self.mass_g/1000) / body.mass[0]
            body.mass[0] = self.mass_g/1000
        mj.mj_setConst(model, data)
        # 使用更新后的铰轴等效惯量，包含活动指质心相对轴线的偏置。
        model.actuator_biasprm[5, 1:3] = [-self.stiffness, -2*sqrt(model.dof_M0[5]*self.stiffness)]


@dataclass(frozen=True)
class Reference:
    """每步左端给定控制，q 多含末端点。边界以整数步索引，时标单位 s。"""
    dt: float
    q: np.ndarray
    velocity: np.ndarray
    target: np.ndarray
    initial_tick: float
    phases: tuple

    @classmethod
    def build(cls, kin, times, q_deg, commands, phases, initial_tick, acceleration, dt, drive=DRIVE):
        """输入前五轴电机角、F6 目标 tick 与区间阶段，时标从零起。柔度只算一次。"""
        times = np.asarray(times, float)
        q = np.asarray(q_deg, float)
        if (not np.isfinite(dt) or dt <= 0 or times.ndim != 1 or len(times) != len(phases)+1
                or len(phases) == 0 or times[0] != 0 or q.shape != (len(times), 5)
                or not np.isfinite(q).all() or not np.isfinite(times).all() or np.any(np.diff(times) <= 0)):
            raise ValueError("Inconsistent motion samples")
        sections = []
        seen = {"initial"}
        for i, phase in enumerate(phases):
            if i == len(phases)-1 or phase != phases[i+1]:
                if phase in seen:
                    raise ValueError(f"Ambiguous checkpoint name: {phase}")
                seen.add(phase)
                end = round(times[i+1]/dt)
                if abs(end*dt-times[i+1]) > 1e-8 or end <= (sections[-1][1] if sections else 0):
                    raise ValueError("Physics step must divide each phase")
                sections.append((phase, end))
        grid = np.arange(sections[-1][1]+1)*dt
        angles = np.deg2rad(kin.effective_model_deg(q))
        ref = np.column_stack([np.interp(grid, times, axis) for axis in angles.T])
        ticks = drive.predict(times, commands, initial_tick, acceleration=acceleration, query=grid[:-1])
        return cls(dt, ref, np.diff(ref, axis=0)/dt, jaw_rad(ticks), initial_tick, tuple(sections))


def bearing_contacts(data):
    """只计法向力为正的接触。椭圆摩擦锥的首个约束即法向力。"""
    for contact in data.contact:
        address = contact.efc_address
        if address >= 0 and data.efc_force[address] > 1e-6:
            yield contact


def checkpoint(model, data):
    """世界坐标系的两块位姿与工具系蓝块中心。不得回流到规划或控制。"""
    angle = float(equivalent_tick(data.qpos[5]))
    lo, hi = JAW["train_tick_bounds"]
    tool = data.site("gripper_frame_link")
    local = (data.body("blue_cube").xpos-tool.xpos) @ tool.xmat.reshape(3, 3)
    fingers = set()
    blue_id = model.geom("blue_cube_geom").id
    for contact in bearing_contacts(data):
        if blue_id in contact.geom:
            for i in contact.geom:
                kind = finger_kind(model, model.geom(i))
                if kind:
                    fingers.add(kind)
    result = dict(jaw_tick=angle, extrapolated=not lo <= angle <= hi, bilateral=len(fingers) == 2,
                  blue_tool_mm=(local*1000).tolist(), torque_nm=float(data.actuator_force[5]))
    for color in ("blue", "green"):
        body = data.body(color+"_cube")
        rot = body.xmat.reshape(3, 3)
        velocity = data.joint(color+"_cube_free").qvel
        result[color] = dict(center_mm=(body.xpos*1000).tolist(), quat_wxyz=body.xquat.tolist(),
                             velocity_m_s=velocity[:3].tolist(), spin_local_rad_s=velocity[3:].tolist(),
                             yaw_deg=float(np.rad2deg(np.arctan2(rot[1, 0], rot[0, 0]))),
                             tilt_deg=float(np.rad2deg(np.arccos(np.clip(rot[2, 2], -1., 1.)))),
                             speed_mm_s=float(np.linalg.norm(velocity[:3])*1000),
                             spin_deg_s=float(np.rad2deg(np.linalg.norm(velocity[3:]))))
    return result


def simulate(model, data, physics, ref, *, monitor=None):
    """仅在 reset 时初始化蓝绿块。monitor 只读每一子步左端的接触解和派生位姿。"""
    physics.apply(model, data, ref.dt)
    mj.mj_resetData(model, data)
    data.qpos[:5] = ref.q[0]
    data.qpos[5] = jaw_rad(ref.initial_tick)
    data.ctrl[:] = data.qpos[:6]
    mj.mj_forward(model, data)
    checkpoints = {"initial": checkpoint(model, data)}
    start = 0
    for phase, end in ref.phases:
        peak = 0.
        for k in range(start, end):
            data.qpos[:5] = data.ctrl[:5] = ref.q[k]
            data.qvel[:5] = ref.velocity[k]
            data.ctrl[5] = ref.target[k]
            mj.mj_step(model, data)
            if data.ncon:
                peak = max(peak, -float(data.contact.dist.min())*1000)
            if monitor is not None:
                # mj_step 推进 qpos/qvel 后，contact、xpos 和 efc_force 仍对应步首。
                monitor(phase, k, data)
        data.qpos[:5] = data.ctrl[:5] = ref.q[end]
        data.qvel[:5] = ref.velocity[end-1]
        mj.mj_forward(model, data)
        if (not np.isfinite(data.qpos).all() or abs(data.time-ref.dt*end) > 1e-7
                or any(w.number for w in data.warning)):
            raise RuntimeError(f"Unstable physics at {phase} step {end}")
        checkpoints[phase] = dict(checkpoint(model, data), time_s=end*ref.dt, peak_penetration_mm=peak)
        start = end
    return checkpoints
