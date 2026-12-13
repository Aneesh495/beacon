"""Exercise a missing registered test through Beacon's actual Godot runner."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile


root = Path(__file__).resolve().parents[1]
godot = shutil.which("godot") or shutil.which("godot4")
if godot is None:
    raise SystemExit("Godot is required to check the missing-suite regression.")

with tempfile.TemporaryDirectory(prefix="beacon-suite-") as tmp:
    workspace = Path(tmp)
    checkout = workspace / "project"
    shutil.copytree(root, checkout, ignore=shutil.ignore_patterns(".git", ".godot"))
    env = dict(os.environ)
    for kind in ("CONFIG", "DATA", "CACHE"):
        directory = workspace / kind.lower()
        directory.mkdir()
        env[f"XDG_{kind}_HOME"] = str(directory)
    # A runner regression must not depend on host benchmark speed.
    (checkout / "tests/stress/test_benchmark_stress.gd").write_text(
        'extends "res://tests/test_base.gd"\n\n'
        'func test_fixture() -> Dictionary:\n'
        '\tassert_true(true, "runner fixture")\n'
        '\treturn get_results()\n', encoding="utf-8")
    common = [godot, "--headless", "--path", str(checkout)]
    subprocess.run(common + ["--editor", "--quit"], env=env, check=True,
                   capture_output=True, text=True, timeout=60)
    entry = common + ["--no-header", "-s", "tests/test_runner.gd"]
    intact = subprocess.run(entry, env=env, capture_output=True, text=True, timeout=90)
    if intact.returncode != 0:
        raise SystemExit(f"Intact fixture failed (exit {intact.returncode}):\n{intact.stdout}\n{intact.stderr}")
    missing = "tests/unit/test_matrix_mn.gd"
    (checkout / missing).unlink()
    result = subprocess.run(entry, env=env, capture_output=True, text=True, timeout=90)
    expected = f"Missing registered suite: res://{missing}"
    if result.returncode != 1 or expected not in result.stdout:
        tail = "\n".join(line for line in result.stdout.splitlines()
                         if "test_matrix_mn" in line or "Failed Assertions" in line
                         or "Suites Executed" in line)
        raise SystemExit(f"Missing suite did not fail explicitly (exit {result.returncode}):\n{tail}\n"
                         + result.stderr)
    print("Beacon runner rejects a missing registered suite.")
