"""Passive, read-only 3D display. The simulation publishes its latest finished pose.

The renderer owns a private model and data. A slow GUI can skip frames but never
drives the controller or writes back to the simulation. Session close stops it.
"""

from __future__ import annotations

import copy
import logging
from threading import Event, Thread
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    import mujoco as mj


class ViewerWindow:
    """Asynchronous desktop window. Call wait_ready only before starting a timed run."""

    def __init__(self, model: mj.MjModel, data: mj.MjData) -> None:
        self._model = copy.copy(model)
        self._ready = Event()
        self._stop = Event()
        self._failure: Exception | None = None
        self._frame = self._snapshot(data)
        self._shown_s: float | None = None
        self._thread = Thread(target=self._render, name="Microban viewer", daemon=True)
        self._thread.start()

    @staticmethod
    def _snapshot(
        data: mj.MjData,
    ) -> tuple[float, tuple[float, ...], tuple[float, ...], tuple[float, ...]]:
        return float(data.time), tuple(data.qpos), tuple(data.qvel), tuple(data.ctrl)

    def publish(self, data: mj.MjData) -> None:
        if not self.closed:
            # Replace a single immutable snapshot. No waiting or unbounded GUI queue.
            self._frame = self._snapshot(data)

    @property
    def closed(self) -> bool:
        return self._stop.is_set()

    @property
    def shown_s(self) -> float | None:
        return self._shown_s

    def wait_ready(self, timeout: float = 15.0) -> None:
        if not self._ready.wait(timeout):
            raise TimeoutError("MuJoCo viewer did not open in time. Check the desktop and OpenGL.")
        if self._failure:
            raise RuntimeError(f"MuJoCo viewer failed: {self._failure}") from self._failure
        if self.closed:
            raise RuntimeError("MuJoCo viewer closed during startup")

    def _render(self) -> None:
        try:
            import mujoco as mj
            from mujoco import viewer

            model = self._model
            data = mj.MjData(model)
            v1 = mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, "Pelvis") >= 0
            if v1:
                # Visual meshes are group 2. Preserve all contact geoms in physics.
                colors = {"R_Tibia": (0.12, 0.78, 0.68), "L_Foot": (0.68, 0.52, 1.0)}
                for i in range(model.ngeom):
                    if model.geom_group[i] == 2:
                        name = model.body(model.geom_bodyid[i]).name
                        model.geom_rgba[i, :3] = colors.get(name, (0.78, 0.85, 0.93))
                model.vis.headlight.ambient[:] = 0.35
            with viewer.launch_passive(
                model, data, show_left_ui=False, show_right_ui=False
            ) as handle:
                if v1:
                    with handle.lock():
                        handle.opt.geomgroup[3] = 0
                        handle.cam.lookat[:] = (0, 0, model.body("Pelvis").pos[2] - 0.075)
                        handle.cam.azimuth = 128
                        handle.cam.elevation = -12
                        handle.cam.distance = 0.57
                while not self.closed and handle.is_running():
                    t, q, v, u = self._frame
                    data.time, data.qpos[:], data.qvel[:], data.ctrl[:] = t, q, v, u
                    mj.mj_forward(model, data)
                    handle.sync()
                    self._shown_s = t
                    self._ready.set()
                    self._stop.wait(1 / 60)
        except Exception as exc:
            self._failure = exc
            logging.getLogger(__name__).exception("MuJoCo window failed")
        finally:
            self._stop.set()
            self._ready.set()

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=2)
