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
        for name in {'amr_odom_from_joints.py', 'amr_diagnostics.py', *settings.LEGACY_LAPTOP_FILES}:
            path = self.control / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(f'# staged {name}\n')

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

    def test_native_runtime_requires_its_shared_modules_not_legacy_wrappers(self):
        (self.control / 'amr_navigation_bridge.py').write_text('# native Pi entrypoint\n')
        (self.control / 'amr_ground_protocol.py').write_text('# shared protocol\n')
        (self.control / 'amr_manual_safety.py').write_text('# manual safety\n')
        (self.control / 'amr_manual_velocity.py').write_text('# manual velocity\n')
        (self.control / 'amr_navigation_link.py').write_text('# navigation link\n')
        (self.control / 'amr_motor_uart.py').write_text('# motor UART core\n')
        (self.control / 'amr_wheel_drive.py').write_text('# wheel drive\n')
        (self.control / 'amr_firmware_link.py').write_text('# firmware link\n')
        (self.control / 'amr_navigation_velocity.py').write_text('# native Gate\n')
        (self.control / 'amr_navigation_task.py').write_text('# native task\n')
        with patch('amr_bringup.settings.serial_path', side_effect=(Path('/dev/null'), Path('/dev/zero'))):
            result = settings.configuration(settings.DEFAULT_CONFIG, 'navigation', 'pi',
                {'control_dir': str(self.control)}, native=True)
        self.assertEqual(self.control.resolve(), result['control_dir'])
        result = settings.configuration(settings.DEFAULT_CONFIG, 'navigation', 'laptop',
            {'control_dir': str(self.control)}, native=True)
        self.assertEqual(self.control.resolve(), result['control_dir'])
        (self.control / 'amr_firmware_link.py').unlink()
        with patch('amr_bringup.settings.serial_path', side_effect=(Path('/dev/null'), Path('/dev/zero'))):
            with self.assertRaisesRegex(ValueError, 'amr_firmware_link.py'):
                settings.configuration(settings.DEFAULT_CONFIG, 'navigation', 'pi',
                    {'control_dir': str(self.control)}, native=True)

    def test_legacy_pi_runtime_checks_its_bridge_dependencies_not_laptop_adapter(self):
        for name in settings.LEGACY_PI_FILES:
            path = self.control / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(f'# staged {name}\n')
        (self.control / 'tools/amr_cmd_vel_adapter.py').unlink()
        self.assertFalse((self.control / 'tools/amr_cmd_vel_adapter.py').exists())
        with patch('amr_bringup.settings.serial_path', side_effect=(Path('/dev/null'), Path('/dev/zero'))):
            result = settings.configuration(settings.DEFAULT_CONFIG, 'teleop', 'pi',
                {'control_dir': str(self.control)}, native=False)
        self.assertEqual(self.control.resolve(), result['control_dir'])
        (self.control / 'amr_wheel_drive.py').unlink()
        with patch('amr_bringup.settings.serial_path', side_effect=(Path('/dev/null'), Path('/dev/zero'))):
            with self.assertRaisesRegex(ValueError, 'amr_wheel_drive.py'):
                settings.configuration(settings.DEFAULT_CONFIG, 'teleop', 'pi',
                    {'control_dir': str(self.control)}, native=False)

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
