"""Run standalone C algorithm tests with GCC; no STM32 hardware required."""
from pathlib import Path
import subprocess
import tempfile
root = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="ackman-task2-") as folder:
    exe = Path(folder) / "test_task2.exe"
    subprocess.run(["gcc", "-std=c99", "-Wall", "-Wextra", "-Werror", "-pedantic", "-I", str(root / "task2"), str(root / "task2/task2.c"), str(root / "tests/test_task2.c"), "-lm", "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
