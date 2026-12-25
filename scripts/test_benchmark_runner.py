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
                    'printf "Suites Executed: 1 (Passed: 1, Failed: 0)\\nTotal Assertions: 2\\nPassed Assertions: 2\\nFailed Assertions: 0\\nALL TEST SUITES PASSED FLAWLESSLY.\\n"\n'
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


    def test_zero_exit_requires_consistent_complete_transcript(self):
        summary = ("Suites Executed: 2 (Passed: 2, Failed: 0)\n"
                   "Total Assertions: 5\nPassed Assertions: 5\nFailed Assertions: 0\n"
                   "ALL TEST SUITES PASSED FLAWLESSLY.\n")
        for transcript in ("", summary.replace("Passed Assertions: 5", "Passed Assertions: 4"),
                           summary + summary, summary + "SCRIPT ERROR: failed load\n"):
            with self.subTest(transcript=transcript), TemporaryDirectory() as work:
                root = Path(work)
                (root / "tools").mkdir()
                (root / "scripts").mkdir()
                tool = root / "tools" / RUNNER.name
                shutil.copyfile(RUNNER, tool)
                child = root / "scripts/run_tests.sh"
                child.write_text("#!/bin/sh\ncat <<'EOF'\n" + transcript + "EOF\nexit 0\n")
                child.chmod(0o755)
                result = subprocess.run([sys.executable, str(tool)], capture_output=True, text=True, timeout=10)
                self.assertNotEqual(result.returncode, 0)
                self.assertNotIn("BENCHMARK COMPLETE", result.stdout)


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
