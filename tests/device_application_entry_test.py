#!/usr/bin/env python3
"""验证硬触发设备入口、默认配置定位和安全失败；不访问真实设备。"""
import configparser
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

GUIDANCE_BINARY = Path(sys.argv.pop(1)).resolve()
GUIDANCE_CONFIG = Path(sys.argv.pop(1)).resolve()
SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"

class DeviceApplicationEntryTest(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory(prefix="mosas device entry ")
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.config_directory = self.root / "config"
        self.config_directory.mkdir()

    def write_config(self, overrides=None):
        config = configparser.ConfigParser(interpolation=None)
        config.read_string(GUIDANCE_CONFIG.read_text())
        config["serial"]["device"] = str(self.root / "no-uart")
        for (section, key), value in (overrides or {}).items():
            if not config.has_section(section):
                config.add_section(section)
            config[section][key] = value
        path = self.config_directory / GUIDANCE_CONFIG.name
        with path.open("w") as output:
            config.write(output)

    def run_app(self, *arguments):
        return subprocess.run([str(GUIDANCE_BINARY), *arguments], cwd=self.root,
                              capture_output=True, text=True, timeout=5)

    def test_missing_default_file(self):
        process = self.run_app()
        self.assertEqual(process.returncode, 2, process.stderr)
        self.assertIn(f"config/{GUIDANCE_CONFIG.name}", process.stderr)
        self.assertIn("加载配置失败", process.stderr)

    def test_failed_start_does_not_change_source_config(self):
        original = GUIDANCE_CONFIG.read_bytes()
        self.write_config()
        process = self.run_app()
        self.assertEqual(process.returncode, 1, process.stderr)
        self.assertIn("打开共享下位机串口", process.stderr)
        self.assertEqual(GUIDANCE_CONFIG.read_bytes(), original)

    def test_removed_keys_and_invalid_exposure_are_rejected_before_io(self):
        for section, key, value in [
            ("camera", "mode", "free_run"), ("camera", "frame_timestamp_domain", "realtime"),
            ("camera", "camera_timestamp_bias_ns", "0"), ("camera", "sample_rate_hz", "120"),
            ("imu", "measurement_latency_ns", "0"), ("imu", "sample_rate_hz", "1000"),
            ("guidance", "history_capacity", "256"), ("sync_calibration", "seconds", "10"),
            ("camera", "auto_exposure", "true"), ("app", "enable_timing_statistics", "maybe"),
            ("hard_sync", "imu_period_s", "0.001"),
            ("hard_sync", "stationary_window_size", "500"),
            ("hard_sync", "stationary_gyro_max_rad_s", "0.05"),
            ("hard_sync", "stationary_acc_min_mps2", "9"),
            ("hard_sync", "stationary_acc_max_mps2", "10.6"),
            ("hard_sync", "pre_motion_buffer_size", "25"),
            ("hard_sync", "motion_backtrack_frames", "15"),
            ("hard_sync", "motion_start_acc_threshold_mps2", "35"),
            ("hard_sync", "use_axial_x_for_motion_start", "false"),
            ("hard_sync", "launch_speed_mps", "20"),
            ("hard_sync", "gravity_mps2", "9.80665"),
        ]:
            with self.subTest(section=section, key=key):
                self.write_config({(section, key): value})
                process = self.run_app()
                self.assertEqual(process.returncode, 2, process.stderr)
                self.assertNotIn("打开共享下位机串口", process.stderr)

    def test_explicit_configuration_and_invalid_arguments(self):
        self.write_config()
        selected = self.root / "selected 320.conf"
        default = self.config_directory / GUIDANCE_CONFIG.name
        default.rename(selected)
        for path in [selected, Path(selected.name)]:
            process = self.run_app("--config", str(path))
            self.assertEqual(process.returncode, 1, process.stderr)
            self.assertIn("打开共享下位机串口", process.stderr)
            self.assertIn(str(selected), process.stdout)
        original = selected.read_bytes()
        default.write_text("invalid default configuration")
        process = self.run_app("--config", str(selected))
        self.assertEqual(process.returncode, 1, process.stderr)
        self.assertEqual(selected.read_bytes(), original)
        for arguments in [("--config",), ("--config", ""), ("--unknown",),
                          ("--config", str(selected), "--config", str(selected)),
                          ("--config", "missing.conf")]:
            with self.subTest(arguments=arguments):
                process = self.run_app(*arguments)
                self.assertEqual(process.returncode, 2, process.stderr)
                self.assertNotIn("打开共享下位机串口", process.stderr)
        process = self.run_app("--help")
        self.assertEqual(process.returncode, 0, process.stderr)
        self.assertIn("--config", process.stdout)

    def test_launcher(self):
        scripts = self.root / "scripts"
        scripts.mkdir()
        unrelated = self.root / "unrelated working directory"
        unrelated.mkdir()
        shutil.copy2(SCRIPTS.parent / "CMakeLists.txt", self.root / "CMakeLists.txt")
        self.write_config()
        script = scripts / "run_guidance.sh"
        shutil.copy2(SCRIPTS / script.name, script)
        for obsolete in [["--config"], ["--", "--timing"]]:
            process = subprocess.run([str(script), *obsolete], cwd=unrelated,
                                     capture_output=True, text=True, timeout=5)
            self.assertEqual(process.returncode, 2, process.stderr)
        build = os.path.relpath(GUIDANCE_BINARY.parent, unrelated)
        process = subprocess.run([str(script), "--skip-build", "--build-dir", build],
                                 cwd=unrelated, capture_output=True, text=True, timeout=5)
        self.assertEqual(process.returncode, 1, process.stderr)
        self.assertIn("打开共享下位机串口", process.stderr)
        selected = unrelated / "selected config.conf"
        shutil.copy2(self.config_directory / GUIDANCE_CONFIG.name, selected)
        (self.config_directory / GUIDANCE_CONFIG.name).unlink()
        process = subprocess.run(
            [str(script), "--skip-build", "--build-dir", build,
             "--config", selected.name], cwd=unrelated,
            capture_output=True, text=True, timeout=5)
        self.assertEqual(process.returncode, 1, process.stderr)
        self.assertIn("打开共享下位机串口", process.stderr)
        self.assertIn(str(selected), process.stdout)

if __name__ == "__main__":
    unittest.main()
