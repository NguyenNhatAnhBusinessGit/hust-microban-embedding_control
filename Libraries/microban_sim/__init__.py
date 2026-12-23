"""Optional desktop simulation. The native package loads only in setup_mujoco."""

from .bridge import MuJoCoTransport
from .mujoco import DriveSample, MuJoCoSimulation, setup_mujoco

__all__ = ["DriveSample", "MuJoCoSimulation", "MuJoCoTransport", "setup_mujoco"]
