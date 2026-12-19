from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="ackman-cmd-") as folder:
    exe=Path(folder)/"cmd_test.exe"
    # Copy source bytes unchanged so quoted headfile.h resolves to test stubs.
    for name in ["cmd.c","pid.c"]:
        (Path(folder)/name).write_bytes((root/"User"/name).read_bytes())
    subprocess.run(["gcc","-std=c99","-Wall","-Wextra","-Werror","-I",str(root/"tests/cmd_stubs"),"-I",str(root/"User"),"-I",str(root/"task2"),str(root/"tests/test_cmd_pid.c"),str(Path(folder)/"cmd.c"),str(Path(folder)/"pid.c"),str(root/"task2/task2.c"),"-lm","-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
