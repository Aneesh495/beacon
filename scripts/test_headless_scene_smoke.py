"""Exercise the CI startup check against real Godot scenes."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


CHECK = Path(__file__).with_name("check_headless_scene.py")


class HeadlessSceneSmokeTest(unittest.TestCase):
    def run_scene(self, script):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "project.godot").write_text(
                'config_version=5\n[application]\nrun/main_scene="res://main.tscn"\n',
                encoding="utf-8",
            )
            (root / "main.tscn").write_text(
                '[gd_scene load_steps=2 format=3]\n'
                '[ext_resource type="Script" path="res://main.gd" id="1"]\n'
                '[node name="Main" type="Node"]\nscript = ExtResource("1")\n',
                encoding="utf-8",
            )
            (root / "main.gd").write_text(script, encoding="utf-8")
            return subprocess.run(
                [sys.executable, str(CHECK), "--project-dir", directory, "--frames", "5"],
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=30,
            )

    def test_valid_scene_starts(self):
        result = self.run_scene('extends Node\nfunc _ready():\n\tprint("SCENE_RAN")\n')
        self.assertEqual(result.returncode, 0, result.stdout)
        self.assertIn("SCENE_RAN", result.stdout)

    def test_invalid_script_fails_despite_zero_engine_exit(self):
        result = self.run_scene("extends Node\nfunc broken(\n")
        self.assertIn("Parse Error", result.stdout)
        self.assertNotEqual(result.returncode, 0, result.stdout)


class HeadlessImportSmokeTest(unittest.TestCase):
    def run_import(self, corrupt):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "project.godot").write_text(
                'config_version=5\n[application]\nconfig/name="Import smoke"\n',
                encoding="utf-8",
            )
            if corrupt:
                (root / "broken.png").write_bytes(b"not a PNG")
            else:
                (root / "valid.svg").write_text(
                    '<svg xmlns="http://www.w3.org/2000/svg" width="1" height="1">'
                    '<rect width="1" height="1"/></svg>',
                    encoding="utf-8",
                )
            result = subprocess.run(
                [sys.executable, str(CHECK), "--project-dir", directory, "--import-only"],
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=30,
            )
            return result, (root / "valid.svg.import").is_file()

    def test_good_asset_is_imported(self):
        result, imported = self.run_import(corrupt=False)
        self.assertEqual(result.returncode, 0, result.stdout)
        self.assertTrue(imported, result.stdout)

    def test_corrupt_asset_fails_the_gate_even_if_engine_exits_zero(self):
        result, _ = self.run_import(corrupt=True)
        self.assertEqual(result.returncode, 1, result.stdout)
        self.assertIn("Error importing 'res://broken.png'", result.stdout)
        self.assertIn("Godot reported an error during asset import.", result.stdout)


class LocalRunnerImportTest(unittest.TestCase):
    def test_runner_stops_after_zero_exit_import_error(self):
        with tempfile.TemporaryDirectory() as directory:
            engine = Path(directory) / "godot"
            engine.write_text(
                '#!/bin/sh\n'
                'case "$*" in\n'
                '  *--version*) echo "fake Godot";;\n'
                '  *--import*|*--editor*) echo "ERROR: failed to import fixture";;\n'
                '  *) echo "SUITE WAS LAUNCHED";;\n'
                'esac\n',
                encoding="utf-8",
            )
            engine.chmod(0o755)
            env = {**os.environ, "PATH": f"{directory}{os.pathsep}{os.environ['PATH']}"}
            result = subprocess.run(
                ["bash", str(CHECK.with_name("run_tests.sh"))],
                cwd=directory, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, timeout=30,
            )
            self.assertNotEqual(result.returncode, 0, result.stdout)
            self.assertIn("Godot reported an error during asset import.", result.stdout)
            self.assertNotIn("SUITE WAS LAUNCHED", result.stdout)


if __name__ == "__main__":
    unittest.main()
