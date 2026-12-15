"""Exercise the release benchmark with actual Godot, including its fail gate."""
from pathlib import Path
import subprocess

PROJECT = Path(__file__).resolve().parents[1]
COMMAND = ["godot", "--headless", "--path", str(PROJECT), "-s", "scripts/benchmark_ekf.gd", "--"]


def main():
    for argument, exit_code, marker in (
        ("--min-hz=1", 0, "EKF median:"),
        ("--min-hz=1000000000", 1, "below configured minimum"),
        ("--min-hz=nan", 2, "positive finite number"),
    ):
        result = subprocess.run(
            COMMAND + [argument], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, timeout=55, check=False,
        )
        if result.returncode != exit_code or marker not in result.stdout or "SCRIPT ERROR:" in result.stdout:
            raise SystemExit(f"Unexpected benchmark result for {argument}:\n{result.stdout}")
    print("EKF benchmark accepted a real sample, enforced its threshold, and rejected invalid input")


if __name__ == "__main__":
    main()
