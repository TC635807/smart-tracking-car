from pathlib import Path
import subprocess, tempfile

root = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="ackman-cam-") as folder:
    exe = Path(folder) / "camera_test.exe"
    subprocess.run(
        [
            "gcc",
            "-std=c99",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-I",
            str(root / "Hardware"),
            str(root / "tests/test_camera.c"),
            "-o",
            str(exe),
            "-lm",
        ],
        check=True,
    )
    subprocess.run([str(exe)], check=True)
