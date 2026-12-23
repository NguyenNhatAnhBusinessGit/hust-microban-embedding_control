"""Optional desktop simulation. The native package loads only in setup_mujoco."""

from .bridge import MuJoCoTransport
from .launcher import open_interface
from .mujoco import DriveSample, MuJoCoSimulation, setup_mujoco

__all__ = ["DriveSample", "MuJoCoSimulation", "MuJoCoTransport", "open_interface", "setup_mujoco"]
