"""Explicit factory for this workspace. Each launch creates a fresh context."""

from .robot import build

__all__ = ["build"]
