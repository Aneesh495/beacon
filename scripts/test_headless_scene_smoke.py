"""Exercise the CI startup check against real Godot scenes."""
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


if __name__ == "__main__":
    unittest.main()
