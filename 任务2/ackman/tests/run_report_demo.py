"""Compile and run Activity 1 & 2 detailed cycle-by-cycle verification tables."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="ackman-task2-demo-") as folder:
    exe = Path(folder) / "task2_report_demo.exe"
    subprocess.run(
        [
            "gcc", "-std=c99", "-Wall", "-Wextra", "-Werror", "-pedantic",
            "-I", str(root / "task2"),
            str(root / "task2/task2.c"),
            str(root / "tests/task2_report_demo.c"),
            "-lm", "-o", str(exe),
        ],
        check=True,
    )
    subprocess.run([str(exe)], check=True)
