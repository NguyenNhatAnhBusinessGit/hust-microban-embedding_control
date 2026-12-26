"""One MuJoCo session. The caller supplies targets and advances simulation time.

The stepped signal carries one observation per driven joint per step() call.
Native dependencies are imported only when starting a desktop simulation.
"""

from __future__ import annotations

import hashlib
import math
from collections.abc import Mapping
from dataclasses import asdict, dataclass
from importlib.resources import files
from pathlib import Path
from types import TracebackType
from typing import TYPE_CHECKING, Any

from equations import CalibrationProfile, DriveDynamics, DriveOutput
from microban_control import C018
from microban_control.profiles import Vec3, finite, integer, positive
from microban_signals import Signal

from .loading import load_model, load_spec

if TYPE_CHECKING:
    import mujoco as mj
    from assemblies import BodyInertia

    from .viewer import ViewerWindow

# Frozen V1 candidate and torque-speed assumptions, not measured firmware gains.
NO_LOAD_RAD_S = 45 * math.pi / 30

# GY-BNO085 in the V1 CAD assembly, in the pelvis frame. The board is parallel to the
# pelvis, so x is forward, y left and z up. The team has not confirmed the location.
IMU_SITE = "imu"
IMU_POSITION_M = (-0.0245, 0.0515, 0.0425)


@dataclass(frozen=True, slots=True)
class DriveSample:
    joint: str
    time_s: float
    position_deg: float
    speed_deg_s: float
    target_deg: float | None
    target_since_s: float | None
    torque_nm: float
    clipped_ms: float
    command_deg: float | None
    effective_target_deg: float | None
    requested_nm: float
    limit_nm: float | None


@dataclass(slots=True)
class _Drive:
    actuator: int
    q: int
    v: int
    lo_deg: float
    hi_deg: float
    cap_nm: float
    dynamics: DriveDynamics
    target: float | None = None
    output: DriveOutput | None = None
    target_since_s: float | None = None
    clipped: int = 0
    first_clip_s: float | None = None


class MuJoCoSimulation:
    """Named hinge control in degrees. Native model/data access uses SI units."""

    def __init__(
        self,
        model: str | Path | None,
        *,
        delay_ms: int,
        supported_v1: bool = False,
        free_v1: bool = False,
    ) -> None:
        try:
            import mujoco as mj
        except ImportError as exc:
            raise ImportError(
                'MuJoCo unavailable. Install with python -m pip install -e ".[mujoco]"'
            ) from exc
        integer(delay_ms, 0, 1000)
        if supported_v1 and free_v1:
            raise ValueError("Choose a supported or a free pelvis")
        self._mj = mj
        self._viewer: ViewerWindow | None = None
        self._supported = supported_v1
        self._free = free_v1
        v1 = supported_v1 or free_v1
        if v1 and model is None:
            model = Path(__file__).resolve().parent / "v1" / "assembled.xml"
            if not model.is_file():
                raise FileNotFoundError(
                    "Missing bundled V1 model. Pull the full checkout and reinstall "
                    'with python -m pip install -e ".[mujoco]" or pass --model PATH.'
                )
        if model is None:
            xml = files(__package__).joinpath("bench.xml").read_bytes()
            self._model = mj.MjModel.from_xml_string(xml.decode("utf-8"))
            self._name = "bench.xml"
        else:
            path = Path(model).resolve()
            xml = path.read_bytes()
            if v1:
                # Compile in memory. Retain all 12 hinges, meshes and actuators.
                spec = load_spec(path)
                root = spec.joint("pelvis_freejoint")
                pelvis = spec.body("Pelvis")
                if root is None or pelvis is None or root.type != mj.mjtJoint.mjJNT_FREE:
                    raise ValueError("Expected the assembled V1 model with its free pelvis")
                if spec.site(IMU_SITE) is None:
                    pelvis.add_site(name=IMU_SITE, pos=IMU_POSITION_M)
                if supported_v1:
                    spec.delete(root)
                    pelvis.pos[2] = 0.35
                    # Fixing a body to the world removes MuJoCo's automatic filtering
                    # of its parent/child collisions. Preserve the two original pairs.
                    for side in ("R", "L"):
                        spec.add_exclude(bodyname1="Pelvis", bodyname2=f"{side}_HipYoke")
                self._model = spec.compile()
                if self._model.nu != 12 or self._model.nq != (12 if supported_v1 else 19):
                    raise ValueError("Expected the 12-joint V1 lower body")
            else:
                self._model = load_model(path)
            self._name = path.name
        self._sha = hashlib.sha256(xml).hexdigest()
        self._data = mj.MjData(self._model)
        self._probe = mj.MjData(self._model)
        self._imu = int(mj.mj_name2id(self._model, mj.mjtObj.mjOBJ_SITE, IMU_SITE))
        self._dt = float(self._model.opt.timestep)
        self._lag = self._count(delay_ms / 1000)
        self._drives: dict[str, _Drive] = {}
        self._busy = False
        self.stepped = Signal[DriveSample]()
        mj.mj_forward(self._model, self._data)

    def open_viewer(self) -> ViewerWindow:
        """Return immediately. A passive viewer displays copies of completed frames."""
        from .viewer import ViewerWindow

        if self.stepped.destroyed:
            raise RuntimeError("Simulation is closed")
        if not self._model.ngeom:
            raise ValueError("This model has no visual geometry. Run main.py --viewer for V1.")
        if self._viewer is None or self._viewer.closed:
            self._viewer = ViewerWindow(self._model, self._data)
        return self._viewer

    def get_model(self) -> mj.MjModel:
        return self._model

    def get_data(self) -> mj.MjData:
        return self._data

    def now(self) -> float:
        return float(self._data.time)

    def body_inertia(self) -> BodyInertia:
        """Compute the current pelvis subtree COM and inertia without advancing time."""
        import numpy as np
        from assemblies import BodyInertia

        m = self._model
        root = int(m.body("Pelvis").id)
        # mj_step ends at the next qpos. Recompute kinematics on a private copy
        # rather than reading stale transforms or mutating the running solver.
        pose = self._mj.MjData(m)
        pose.qpos[:] = self._data.qpos
        self._mj.mj_kinematics(m, pose)
        self._mj.mj_comPos(m, pose)
        com = pose.subtree_com[root]
        tensor = np.zeros((3, 3))
        subtree = {root}
        for i in range(root, m.nbody):
            if i != root and int(m.body_parentid[i]) not in subtree:
                continue
            subtree.add(i)
            rotation = pose.ximat[i].reshape(3, 3)
            r = pose.xipos[i] - com
            tensor += (rotation * m.body_inertia[i]) @ rotation.T
            tensor += m.body_mass[i] * ((r @ r) * np.eye(3) - np.outer(r, r))

        def vec(row: Any) -> Vec3:
            return float(row[0]), float(row[1]), float(row[2])

        return BodyInertia(
            self.now(),
            float(m.body_subtreemass[root]),
            vec(com),
            (vec(tensor[0]), vec(tensor[1]), vec(tensor[2])),
        )

    @property
    def has_imu(self) -> bool:
        return self._imu >= 0

    def read_imu(self) -> tuple[Vec3, Vec3]:
        """Ideal acceleration (m/s²) and angular rate (rad/s) in the IMU site's axes at now().

        Like a real accelerometer it reads +g on z when level and still. No noise, bias,
        filter or range limit. Reading never changes the motion.
        """
        if self._imu < 0:
            raise ValueError(f"{self._name} has no IMU site")
        import numpy as np

        mj, m, probe = self._mj, self._model, self._probe
        # Native sensors describe the state before the last step. Evaluate a private copy
        # of the current state instead, on the same clock as the joint angles.
        kind = mj.mjtState.mjSTATE_INTEGRATION
        state = np.empty(mj.mj_stateSize(m, kind))
        mj.mj_getState(m, self._data, state, kind)
        mj.mj_setState(m, probe, state, kind)
        mj.mj_forward(m, probe)
        if m.body_weldid[m.site_bodyid[self._imu]] == 0:
            # MuJoCo reports zero acceleration on a fixed body. A real sensor feels gravity.
            up = -(probe.site_xmat[self._imu].reshape(3, 3).T @ m.opt.gravity)
            return (float(up[0]), float(up[1]), float(up[2])), (0.0, 0.0, 0.0)
        mj.mj_rnePostConstraint(m, probe)
        velocity, acceleration = np.empty(6), np.empty(6)
        site = mj.mjtObj.mjOBJ_SITE
        mj.mj_objectVelocity(m, probe, site, self._imu, velocity, 1)
        mj.mj_objectAcceleration(m, probe, site, self._imu, acceleration, 1)
        # Both spatial vectors hold the angular part first.
        ax, ay, az = map(float, acceleration[3:])
        gx, gy, gz = map(float, velocity[:3])
        return (ax, ay, az), (gx, gy, gz)

    def read_orientation(self) -> tuple[float, float, float, float]:
        """Exact pelvis attitude at now(), pelvis to world as x, y, z, w. No estimator error."""
        root = self._model.body("Pelvis")
        if self._free:
            base = int(self._model.joint("pelvis_freejoint").qposadr[0])
            w, x, y, z = map(float, self._data.qpos[base + 3 : base + 7])
        else:
            w, x, y, z = map(float, root.quat)
        return x, y, z, w

    def place(
        self,
        pose_deg: Mapping[str, float],
        speed_deg_s: Mapping[str, float] | None = None,
        held_deg: Mapping[str, float] | None = None,
    ) -> None:
        """Start from an observed pose. held_deg lists commands that were already in effect.

        A free V1 is set down at rest with both feet flat on the floor. Joints you leave
        out stay at zero.
        """
        if self._busy or self.stepped.destroyed or self.now() != 0:
            raise RuntimeError("Place the model before its first step")
        speeds = speed_deg_s or {}
        finite(*pose_deg.values(), *speeds.values())
        for joint in (*pose_deg, *speeds):
            self.register_joint(joint)
        for joint, angle in pose_deg.items():
            self._data.qpos[self._drives[joint].q] = math.radians(angle)
        for joint, speed in speeds.items():
            self._data.qvel[self._drives[joint].v] = math.radians(speed)
        if self._free:
            self._stand()
        for joint, angle in (held_deg or {}).items():
            self.set_target_deg(joint, angle)
            drive = self._drives[joint]
            drive.dynamics.prime(angle, float(self._data.qpos[drive.q]))
        self._mj.mj_forward(self._model, self._data)

    def _stand(self) -> None:
        """Tilt and lower the free pelvis until both soles rest on the floor."""
        import numpy as np

        mj, m, d = self._mj, self._model, self._data
        base = int(m.joint("pelvis_freejoint").qposadr[0])
        soles = [int(m.site(f"{side}_sole").id) for side in ("R", "L")]
        d.qpos[base : base + 7] = (0, 0, 0, 1, 0, 0, 0)
        mj.mj_kinematics(m, d)
        right, left = (d.site_xmat[i].reshape(3, 3)[:, 2].copy() for i in soles)
        if right @ left < math.cos(math.radians(3)):
            raise ValueError("The feet are not parallel, so they cannot both be flat on the floor")
        up = (right + left) / np.linalg.norm(right + left)
        tilt = np.empty(4)
        mj.mju_quatZ2Vec(tilt, up)
        mj.mju_negQuat(d.qpos[base + 3 : base + 7], tilt)
        mj.mj_kinematics(m, d)
        heights = [float(d.site_xpos[i][2]) for i in soles]
        if abs(heights[0] - heights[1]) > 0.005:
            raise ValueError("One foot is off the floor")
        d.qpos[base + 2] = -min(heights)

    def _count(self, seconds: float) -> int:
        count = round(seconds / self._dt)
        if not math.isclose(count * self._dt, seconds, rel_tol=0, abs_tol=1e-12):
            raise ValueError("Delay and runtime interval must be whole MuJoCo timesteps")
        return count

    def register_joint(self, joint: str, calibration: CalibrationProfile | None = None) -> None:
        """Resolve by name and actual qpos/dof addresses, independent of XML order."""
        if joint in self._drives:
            if calibration is not None and calibration != self.calibration(joint):
                raise ValueError(f"Conflicting calibration for {joint}")
            return
        m, mj = self._model, self._mj
        j = int(mj.mj_name2id(m, mj.mjtObj.mjOBJ_JOINT, joint))
        if j < 0 or m.jnt_type[j] != mj.mjtJoint.mjJNT_HINGE:
            raise ValueError(f"Expected a named hinge in {self._name}: {joint}")
        ids = [
            i
            for i in range(m.nu)
            if m.actuator_trntype[i] == mj.mjtTrn.mjTRN_JOINT and m.actuator_trnid[i, 0] == j
        ]
        if len(ids) != 1:
            raise ValueError(f"{joint} requires one direct motor")
        i = ids[0]
        if (
            m.actuator_gear[i, 0] != 1
            or m.actuator_gainprm[i, 0] != 1
            or m.actuator_gaintype[i] != mj.mjtGain.mjGAIN_FIXED
            or m.actuator_biastype[i] != mj.mjtBias.mjBIAS_NONE
            or m.actuator_dyntype[i] != mj.mjtDyn.mjDYN_NONE
        ):
            raise ValueError(f"{joint} requires a unit-gear torque motor")
        cap = C018.rated_torque_nm
        for limited, bounds in (
            (m.actuator_ctrllimited[i], m.actuator_ctrlrange[i]),
            (m.actuator_forcelimited[i], m.actuator_forcerange[i]),
            (m.jnt_actfrclimited[j], m.jnt_actfrcrange[j]),
        ):
            if limited:
                cap = min(cap, -float(bounds[0]), float(bounds[1]))
        if cap <= 0:
            raise ValueError(f"{joint} needs bidirectional torque")
        lo, hi = (-math.inf, math.inf)
        if m.jnt_limited[j]:
            lo, hi = map(math.degrees, m.jnt_range[j])
        v = int(m.jnt_dofadr[j])
        if calibration is None:
            calibration = CalibrationProfile(
                delay_ms=self._lag * self._dt * 1000,
                damping_nm_s_rad=float(m.dof_damping[v]),
                friction_nm=float(m.dof_frictionloss[v]),
            )
        else:
            # Replace each native coefficient exactly once. MuJoCo solves these
            # passive forces even with motor torque disabled.
            m.dof_damping[v] = calibration.damping_nm_s_rad
            m.dof_frictionloss[v] = calibration.friction_nm
        self._drives[joint] = _Drive(
            i, int(m.jnt_qposadr[j]), v, lo, hi, cap, DriveDynamics(calibration, self._dt)
        )

    def calibration(self, joint: str) -> CalibrationProfile:
        self.register_joint(joint)
        return self._drives[joint].dynamics.profile

    def joint_limits_deg(self, joint: str) -> tuple[float, float]:
        self.register_joint(joint)
        d = self._drives[joint]
        return d.lo_deg, d.hi_deg

    def position_deg(self, joint: str) -> float:
        self.register_joint(joint)
        return math.degrees(self._data.qpos[self._drives[joint].q])

    def speed_deg_s(self, joint: str) -> float:
        self.register_joint(joint)
        return math.degrees(self._data.qvel[self._drives[joint].v])

    def set_target_deg(self, joint: str, angle: float) -> None:
        """Hold an absolute joint angle until replaced or stopped."""
        if self.stepped.destroyed:
            raise RuntimeError("Simulation is closed")
        finite(angle)
        self.register_joint(joint)
        drive = self._drives[joint]
        if not drive.lo_deg <= angle <= drive.hi_deg:
            raise ValueError(f"{joint} target outside model limits: {angle} degrees")
        drive.target = angle

    def stop(self, joint: str) -> None:
        drive = self._drives[joint]
        drive.target = None
        drive.output = None
        drive.target_since_s = None
        drive.dynamics.reset()
        self._data.ctrl[drive.actuator] = 0.0

    def _integrate(self, drive: _Drive) -> None:
        if drive.target is None:
            return
        output = drive.dynamics.step(
            drive.target,
            float(self._data.qpos[drive.q]),
            float(self._data.qvel[drive.v]),
            rated_nm=drive.cap_nm,
            stall_nm=C018.stall_torque_nm,
            no_load_rad_s=NO_LOAD_RAD_S,
        )
        if drive.output is None or drive.output.delayed_deg != output.delayed_deg:
            drive.target_since_s = self.now()
        drive.output = output
        if abs(output.requested_nm) > output.limit_nm:
            drive.clipped += 1
            if drive.first_clip_s is None:
                drive.first_clip_s = self.now()
        self._data.ctrl[drive.actuator] = output.applied_nm

    def step(self, seconds: float | None = None) -> None:
        """Advance one native step or a whole number of steps. No wall-clock sleep."""
        if self._busy or self.stepped.destroyed:
            raise RuntimeError("Cannot step a closed or already advancing simulation")
        interval = self._dt if seconds is None else seconds
        positive(interval)
        count = self._count(interval)
        if count < 1 or self._model.opt.timestep != self._dt:
            raise ValueError("Use at least one step at the original timestep")
        self._busy = True
        try:
            before = {name: d.clipped for name, d in self._drives.items()}
            for _ in range(count):
                for drive in self._drives.values():
                    self._integrate(drive)
                self._mj.mj_step(self._model, self._data)
            if self._data.warning.number.any():
                raise RuntimeError("MuJoCo reported a numerical warning")
            if self._viewer is not None:
                self._viewer.publish(self._data)
            for name, previous in before.items():
                drive = self._drives[name]
                self.stepped.fire(
                    DriveSample(
                        name,
                        self.now(),
                        self.position_deg(name),
                        self.speed_deg_s(name),
                        drive.output.delayed_deg if drive.output else None,
                        drive.target_since_s,
                        float(self._data.ctrl[drive.actuator]),
                        (drive.clipped - previous) * self._dt * 1000,
                        drive.target,
                        drive.output.effective_deg if drive.output else None,
                        drive.output.requested_nm if drive.output else 0.0,
                        drive.output.limit_nm if drive.output else None,
                    )
                )
        finally:
            self._busy = False

    def summary(self) -> dict[str, object]:
        profiles = [d.dynamics.profile for d in self._drives.values()]

        def common(field: str, fallback: float) -> float | None:
            values = {float(getattr(p, field)) for p in profiles}
            return next(iter(values), fallback) if len(values) <= 1 else None

        return {
            "source": "simulation",
            "engine": "mujoco",
            "version": self._mj.__version__,
            "model": self._name,
            "supported_v1": self._supported,
            "pelvis": "supported" if self._supported else "free" if self._free else None,
            "imu_position_m": list(map(float, self._model.site_pos[self._imu]))
            if self.has_imu
            else None,
            "pelvis_height_m": 0.35 if self._supported else None,
            "actuators": int(self._model.nu),
            "meshes": int(self._model.nmesh),
            "xml_sha256": self._sha,
            "timestep_s": self._dt,
            "delay_ms": common("delay_ms", self._lag * self._dt * 1000),
            "kp_nm_rad": common("kp_nm_rad", CalibrationProfile().kp_nm_rad),
            "kd_nm_s_rad": common("kd_nm_s_rad", CalibrationProfile().kd_nm_s_rad),
            "no_load_rad_s": NO_LOAD_RAD_S,
            "rated_nm": C018.rated_torque_nm,
            "stall_nm": C018.stall_torque_nm,
            "elapsed_s": self.now(),
            "joints": {
                k: {
                    "first_clip_s": d.first_clip_s,
                    "clipped_s": d.clipped * self._dt,
                    "calibration": asdict(d.dynamics.profile),
                    "effective_delay_ms": d.dynamics.delay_steps * self._dt * 1000,
                }
                for k, d in self._drives.items()
            },
            "electrical_model": None,
        }

    def close(self) -> None:
        if self._viewer is not None:
            self._viewer.close()
        for joint in self._drives:
            self.stop(joint)
        self.stepped.destroy()

    def __enter__(self) -> MuJoCoSimulation:
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc: BaseException | None,
        tb: TracebackType | None,
    ) -> None:
        self.close()


def setup_mujoco(
    model: str | Path | None = None,
    *,
    delay_ms: int = 0,
    supported_v1: bool = False,
    free_v1: bool = False,
    calibrations: Mapping[str, CalibrationProfile] | None = None,
) -> MuJoCoSimulation:
    """Load a trusted MJCF or use the packaged bench.

    supported_v1 loads the full V1 with its pelvis fixed above the floor. free_v1 loads
    the same robot standing on the floor.
    """
    sim = MuJoCoSimulation(model, delay_ms=delay_ms, supported_v1=supported_v1, free_v1=free_v1)
    try:
        if calibrations is not None:
            for name, profile in calibrations.items():
                sim.register_joint(name, profile)
        return sim
    except BaseException:
        sim.close()
        raise
