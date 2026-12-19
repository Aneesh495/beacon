"""Exercise the release benchmarks with actual Godot, including their fail gates."""
from pathlib import Path
import subprocess

PROJECT = Path(__file__).resolve().parents[1]
COMMAND = ["godot", "--headless", "--path", str(PROJECT)]


def check(script, option, median):
    for argument, exit_code, marker in (
        (f"{option}=1", 0, median),
        (f"{option}=1000000000", 1, "below configured minimum"),
        (f"{option}=nan", 2, "positive finite number"),
    ):
        result = subprocess.run(
            COMMAND + ["-s", script, "--", argument], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, timeout=55, check=False,
        )
        if result.returncode != exit_code or marker not in result.stdout or "SCRIPT ERROR:" in result.stdout:
            raise SystemExit(f"Unexpected benchmark result for {script} {argument}:\n{result.stdout}")


def main():
    check("scripts/benchmark_ekf.gd", "--min-hz", "EKF median:")
    check("scripts/benchmark_kd_tree.gd", "--min-qps", "KD-Tree median:")
    print("Both benchmarks accepted a sample, enforced their thresholds, and rejected invalid input")


if __name__ == "__main__":
    main()
