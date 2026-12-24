"""Typed V1 composition, usable without the desktop simulator."""

from .bipedal_rigidbody import BipedalRigidBody, BodyInertia, Leg
from .config import JOINT_NAMES, BipedConfig

__all__ = ["BipedalRigidBody", "BodyInertia", "Leg", "JOINT_NAMES", "BipedConfig"]
