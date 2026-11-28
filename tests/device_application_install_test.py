#!/usr/bin/env python3
"""验证硬触发应用安装产物的配置定位与源码配置隔离，不访问真实设备。"""
import configparser
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

BUILD_DIRECTORY = Path(sys.argv.pop(1)).resolve()

class DeviceApplicationInstallTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        temporary = tempfile.TemporaryDirectory(prefix="mosas installed runtime ")
        cls.addClassCleanup(temporary.cleanup)
        cls.root = Path(temporary.name)
        cls.prefix = cls.root / "installation"
        cls.config_directory = cls.prefix / "etc/mosas"
        cls.unrelated = cls.root / "unrelated working directory"
        cls.unrelated.mkdir()
        manifest = BUILD_DIRECTORY / "install_manifest.txt"
        original = manifest.read_bytes() if manifest.exists() else None
        def restore_manifest():
            if original is None:
                manifest.unlink(missing_ok=True)
            else:
                manifest.write_bytes(original)
        cls.addClassCleanup(restore_manifest)
        process = subprocess.run(["cmake", "--install", str(BUILD_DIRECTORY), "--prefix", str(cls.prefix)],
                                 capture_output=True, text=True, timeout=30)
        if process.returncode:
            raise RuntimeError(process.stdout + process.stderr)
        cls.default = (cls.config_directory / "mosas_guidance.conf").read_text()

    def write_safe_config(self, directory):
        config = configparser.ConfigParser(interpolation=None)
        config.read_string(self.default)
        config["serial"]["device"] = str(self.root / "no-uart")
        directory.mkdir(parents=True, exist_ok=True)
        with (directory / "mosas_guidance.conf").open("w") as output:
            config.write(output)

    def test_installed_entry_and_launcher(self):
        self.write_safe_config(self.config_directory)
        decoy = self.unrelated / "config"
        decoy.mkdir(exist_ok=True)
        (decoy / "mosas_guidance.conf").write_text("invalid working-directory configuration")
        for executable in ["mosas_guidance_app", "run_guidance.sh"]:
            process = subprocess.run([str(self.prefix / "bin" / executable)], cwd=self.unrelated,
                                     capture_output=True, text=True, timeout=5)
            self.assertEqual(process.returncode, 1, process.stderr)
            self.assertIn("打开共享下位机串口", process.stderr)
            self.assertNotIn("CMake Error", process.stderr)
        for removed in [self.prefix / "bin/mosas_sync_calibration_app",
                        self.prefix / "bin/run_sync_calibration.sh",
                        self.prefix / "bin/calibrate_camera_imu_sync.py",
                        self.config_directory / "mosas_sync_calibration.conf"]:
            self.assertFalse(removed.exists())

    def test_explicit_installed_configuration(self):
        self.assertTrue((self.config_directory / "mosas_guidance_qvga.conf").is_file())
        self.write_safe_config(self.unrelated)
        selected = self.unrelated / "selected config.conf"
        (self.unrelated / "mosas_guidance.conf").rename(selected)
        for executable in ["mosas_guidance_app", "run_guidance.sh"]:
            process = subprocess.run(
                [str(self.prefix / "bin" / executable), "--config", selected.name],
                cwd=self.unrelated, capture_output=True, text=True, timeout=5)
            self.assertEqual(process.returncode, 1, process.stderr)
            self.assertIn("打开共享下位机串口", process.stderr)
            self.assertIn(str(selected), process.stdout)
        selected.unlink()
        process = subprocess.run(
            [str(self.prefix / "bin/mosas_guidance_app"), "--config", str(selected)],
            cwd=self.unrelated, capture_output=True, text=True, timeout=5)
        self.assertEqual(process.returncode, 2, process.stderr)
        self.assertNotIn("打开共享下位机串口", process.stderr)

    def test_missing_installed_configuration_does_not_fall_back(self):
        self.write_safe_config(self.unrelated / "config")
        shutil.rmtree(self.config_directory)
        process = subprocess.run([str(self.prefix / "bin/mosas_guidance_app")], cwd=self.unrelated,
                                 capture_output=True, text=True, timeout=5)
        self.assertEqual(process.returncode, 2, process.stderr)
        self.assertIn(str(self.config_directory / "mosas_guidance.conf"), process.stderr)
        self.assertNotIn("打开共享下位机串口", process.stderr)

if __name__ == "__main__":
    unittest.main()
