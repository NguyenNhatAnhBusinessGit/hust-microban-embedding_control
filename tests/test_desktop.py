"""Offline setup checks. No downloads, real GUI or environment edits."""

from __future__ import annotations

import os
import subprocess
import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from main import ensure_viewer_python
from tools import desktop


class DesktopTests(unittest.TestCase):
    def test_setup_never_installs_into_global_python(self) -> None:
        with patch.object(sys, "prefix", sys.base_prefix), patch.object(desktop, "run") as run:
            with self.assertRaisesRegex(RuntimeError, "local .venv"):
                desktop.setup(refresh=True)
            run.assert_not_called()

    def test_setup_checks_before_marking_ready_and_skips_offline_repeat(self) -> None:
        with TemporaryDirectory() as tmp:
            root = Path(tmp).resolve()
            marker = root / ".microban-desktop"
            with (
                patch.object(desktop, "ENV", root),
                patch.object(desktop, "READY", marker),
                patch.object(sys, "prefix", str(root)),
                patch.object(sys, "platform", "win32"),
                patch.object(desktop, "find_spec", return_value=True),
                patch.object(desktop, "run") as run,
                patch("builtins.print"),
            ):
                run.side_effect = [None, None, subprocess.CalledProcessError(1, "model")]
                with self.assertRaises(subprocess.CalledProcessError):
                    desktop.setup(refresh=False)
                self.assertFalse(marker.exists())
                run.side_effect = None
                run.reset_mock()
                desktop.setup(refresh=False)
                self.assertTrue(marker.is_file())
                self.assertIn(".[mujoco,serial,dev]", run.call_args_list[0].args)
                self.assertEqual(run.call_args_list[1].args, ("-m", "pip", "check"))
                run.reset_mock()
                desktop.setup(refresh=False)
                run.assert_not_called()
                with patch.object(desktop, "fingerprint", return_value="updated"):
                    desktop.setup(refresh=False)
                self.assertEqual(marker.read_text(encoding="utf-8"), "updated")

    def test_macos_uses_matching_mjpython_once_and_preserves_arguments(self) -> None:
        with TemporaryDirectory() as tmp:
            binary = Path(tmp) / "bin with spaces"
            binary.mkdir()
            launcher = binary / "mjpython"
            with (
                patch.object(sys, "platform", "darwin"),
                patch.object(sys, "executable", str(binary / "python")),
                patch.object(sys, "argv", ["main.py", "--viewer", "--seconds", "12"]),
                patch.dict(os.environ, {"MJPYTHON_BIN": ""}),
                patch("os.execv") as restart,
            ):
                with self.assertRaisesRegex(FileNotFoundError, "Start V1.command"):
                    ensure_viewer_python()
                launcher.touch()
                ensure_viewer_python()
                restart.assert_called_once_with(str(launcher), [str(launcher), *sys.argv])
                os.environ["MJPYTHON_BIN"] = str(launcher)
                ensure_viewer_python()
                self.assertEqual(restart.call_count, 1)

    def test_non_mac_launch_does_not_reexecute(self) -> None:
        with patch.object(sys, "platform", "win32"), patch("os.execv") as restart:
            ensure_viewer_python()
            restart.assert_not_called()
