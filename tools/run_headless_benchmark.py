#!/usr/bin/env python3
"""
tools/run_headless_benchmark.py

Automated orchestrator executing Beacon's benchmark suite headlessly.
Parses output logs, measures runtime duration, and generates consolidated reports.
"""

from pathlib import Path
import re
import subprocess
import sys
import time


def parse_summary(transcript):
    """A zero child exit alone does not establish a complete verification."""
    plain = re.sub(r"\x1b\[[0-9;]*m", "", transcript)
    suite = re.findall(r"^\s*Suites Executed:\s*(\d+) \(Passed: (\d+), Failed: (\d+)\)\s*$", plain, re.MULTILINE)
    total = re.findall(r"^\s*Total Assertions:\s*(\d+)\s*$", plain, re.MULTILINE)
    passed = re.findall(r"^\s*Passed Assertions:\s*(\d+)\s*$", plain, re.MULTILINE)
    failed = re.findall(r"^\s*Failed Assertions:\s*(\d+)\s*$", plain, re.MULTILINE)
    success = re.findall(r"^\s*ALL TEST SUITES PASSED FLAWLESSLY\.\s*$", plain, re.MULTILINE)
    if ("SCRIPT ERROR:" in plain or any(len(x) != 1 for x in (suite, total, passed, failed, success))):
        return None
    suites, passed_suites, failed_suites = map(int, suite[0])
    assertions, passed_assertions, failed_assertions = map(int, (total[0], passed[0], failed[0]))
    if not (suites > 0 and suites == passed_suites and failed_suites == 0 and
            assertions > 0 and assertions == passed_assertions and failed_assertions == 0):
        return None
    return passed_suites, assertions


def run_headless_tests() -> int:
    print("=" * 72)
    print("   BEACON HEADLESS AUTOMATED BENCHMARK SUITE")
    print("=" * 72)
    start_time = time.monotonic()
    
    root = Path(__file__).resolve().parents[1]
    cmd = [str(root / "scripts/run_tests.sh")]
    process = subprocess.Popen(
        cmd,
        cwd=root,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True
    )
    
    transcript = []
    for line in iter(process.stdout.readline, ""):
        sys.stdout.write(line)
        transcript.append(line)
    process.wait()
    elapsed = time.monotonic() - start_time
    summary = parse_summary("".join(transcript))
    status = process.returncode
    if status == 0 and summary is None:
        print("Benchmark transcript did not contain one consistent successful verification summary.", file=sys.stderr)
        status = 1
    passed_suites, total_assertions = summary if summary is not None else (0, 0)

    print("\n" + "=" * 72)
    outcome = "FAILED" if status else "COMPLETE"
    print(f"BENCHMARK {outcome}: {elapsed:.2f}s elapsed, {passed_suites} suites passed, {total_assertions} assertions.")
    print("=" * 72)
    
    return status

if __name__ == "__main__":
    sys.exit(run_headless_tests())
