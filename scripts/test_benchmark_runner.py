"""Exercise headless benchmark and scenario CLIs outside the checkout."""

import json

from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest


RUNNER = Path(__file__).resolve().parents[1] / "tools" / "run_headless_benchmark.py"


class BenchmarkRunnerTest(unittest.TestCase):
    def test_suite_runs_from_the_project_not_the_callers_directory(self):
        for child_status in (0, 7):
            with self.subTest(child_status=child_status), TemporaryDirectory() as tmp:
                base = Path(tmp)
                root, caller = base / "project with spaces", base / "caller"
                caller.mkdir()
                (root / "tools").mkdir(parents=True)
                (root / "scripts").mkdir()
                tool = root / "tools" / RUNNER.name
                shutil.copyfile(RUNNER, tool)
                child = root / "scripts/run_tests.sh"
                child.write_text(
                    '#!/bin/sh\n'
                    'printf "working directory: %s\\n" "$PWD"\n'
                    f'exit {child_status}\n',
                    encoding="utf-8",
                )
                child.chmod(0o755)
                result = subprocess.run(
                    [sys.executable, str(tool)], cwd=caller, text=True,
                    capture_output=True, timeout=10,
                )
                self.assertEqual(result.returncode, child_status, result.stderr)
                self.assertIn(f"working directory: {root.resolve()}", result.stdout)
                self.assertEqual("BENCHMARK COMPLETE" in result.stdout, child_status == 0)


class ScenarioSynthesizerTest(unittest.TestCase):
    def test_merge_keeps_the_full_requested_vehicle_count(self):
        tool = RUNNER.with_name("scenario_synthesizer.py")
        with TemporaryDirectory() as work:
            for requested in (1, 5, 8):
                with self.subTest(requested=requested):
                    result = subprocess.run(
                        [sys.executable, str(tool), "merge", "scenario.json", str(requested)],
                        cwd=work, capture_output=True, text=True, timeout=10,
                    )
                    self.assertEqual(result.returncode, 0, result.stderr)
                    scenario = json.loads(Path(work, "scenario.json").read_text())
                    self.assertEqual(scenario["scenario_id"], f"procedural_merge_{requested}v")
                    self.assertEqual(len(scenario["vehicles"]), requested)
                    self.assertIn(f"({requested} vehicles)", result.stdout)


if __name__ == "__main__":
    unittest.main()
