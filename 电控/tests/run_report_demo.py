"""Compile and run Activity 1 & 2 detailed cycle-by-cycle verification tables (Chinese UTF-8)."""
from pathlib import Path
import subprocess
import sys
import tempfile

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

root = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="ackman-task2-demo-") as folder:
    exe = Path(folder) / "task2_report_demo.exe"
    subprocess.run(
        [
            "gcc", "-std=c99", "-Wall", "-Wextra", "-Werror", "-pedantic",
            "-finput-charset=UTF-8", "-fexec-charset=UTF-8",
            "-I", str(root / "task2"),
            str(root / "task2/task2.c"),
            str(root / "tests/task2_report_demo.c"),
            "-lm", "-o", str(exe),
        ],
        check=True,
    )
    res = subprocess.run([str(exe)], check=True, capture_output=True)
    print(res.stdout.decode("utf-8", errors="replace"), end="")
