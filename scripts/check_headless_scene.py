"""Smoke-test main scene startup; Godot can log fatal script errors and exit zero."""
import argparse
from pathlib import Path
import subprocess
import sys


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--project-dir", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument("--frames", type=int, default=60)
    args = parser.parse_args()
    result = subprocess.run(
        ["godot", "--headless", "--path", str(args.project_dir), "--quit-after", str(args.frames)],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace", timeout=60,
    )
    print(result.stdout, end="")
    if result.returncode:
        return result.returncode
    if any(line.startswith(("SCRIPT ERROR:", "ERROR:")) for line in result.stdout.splitlines()):
        print("Godot reported an error during main scene startup.", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
