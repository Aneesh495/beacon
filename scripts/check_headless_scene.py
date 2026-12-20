"""Check project imports and startup; Godot can log errors and exit zero."""
import argparse
from pathlib import Path
import subprocess
import sys


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--project-dir", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument("--godot-bin", default="godot", help="Godot executable to run")
    parser.add_argument("--frames", type=int, default=60)
    parser.add_argument("--import-only", action="store_true", help="Import project assets without starting the main scene")
    args = parser.parse_args()
    if args.frames <= 0:
        parser.error("--frames must be positive")
    operation = "asset import" if args.import_only else "main scene startup"
    mode = ["--import", "--quit"] if args.import_only else ["--quit-after", str(args.frames)]
    timeout = 60
    try:
        result = subprocess.run(
            [args.godot_bin, "--headless", "--path", str(args.project_dir), *mode],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace", timeout=timeout,
        )
    except subprocess.TimeoutExpired as exc:
        output = exc.output
        if isinstance(output, bytes):
            output = output.decode(errors="replace")
        if output:
            print(output, end="")
        print(f"Godot {operation} timed out after {timeout} seconds.", file=sys.stderr)
        return 1
    print(result.stdout, end="")
    if result.returncode:
        return result.returncode
    if any(line.startswith(("SCRIPT ERROR:", "ERROR:")) for line in result.stdout.splitlines()):
        print(f"Godot reported an error during {operation}.", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
