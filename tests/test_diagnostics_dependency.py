"""The shared diagnostics helper is a staged import dependency in bringup."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

from amr_bringup import settings


class DiagnosticsDependencyTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.control = Path(self.temp.name)
        (self.control / 'amr_odom_from_joints.py').write_text('# staged odometry entrypoint\n')
        (self.control / 'amr_diagnostics.py').write_text('# staged diagnostics helper\n')

    def tearDown(self):
        self.temp.cleanup()

    def configure(self):
        return settings.configuration(settings.DEFAULT_CONFIG, 'teleop', 'laptop',
            {'control_dir': str(self.control)}, native=False)

    def test_helper_present_is_accepted_when_diagnostics_disabled_or_enabled(self):
        for enabled in ('0', '1'):
            with self.subTest(enabled=enabled), patch.dict(os.environ, AMR_DIAGNOSTICS=enabled):
                self.assertEqual(self.control.resolve(), self.configure()['control_dir'])

    def test_helper_missing_fails_preflight_in_both_modes(self):
        (self.control / 'amr_diagnostics.py').unlink()
        for enabled in ('0', '1'):
            with self.subTest(enabled=enabled), patch.dict(os.environ, AMR_DIAGNOSTICS=enabled):
                with self.assertRaisesRegex(ValueError, 'File missing or unreadable'):
                    self.configure()

    def test_unreadable_helper_fails_preflight(self):
        target = (self.control / 'amr_diagnostics.py').resolve()
        original_access = os.access
        def access(path, mode):
            return False if Path(path).resolve() == target else original_access(path, mode)
        with patch('amr_bringup.settings.os.access', side_effect=access):
            with self.assertRaisesRegex(ValueError, 'File missing or unreadable'):
                self.configure()

    def test_unimportable_helper_fails_before_runtime_optional_mode_is_considered(self):
        (self.control / 'amr_diagnostics.py').write_text('def broken(:\n')
        env = os.environ.copy()
        env['PYTHONPATH'] = str(self.control)
        env['AMR_DIAGNOSTICS'] = '0'
        proc = subprocess.run([sys.executable, '-c', 'from amr_diagnostics import optional_log'],
                              cwd=self.control, env=env, text=True,
                              stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=5)
        self.assertNotEqual(0, proc.returncode)
        self.assertIn('SyntaxError', proc.stderr)


if __name__ == '__main__':
    unittest.main()
