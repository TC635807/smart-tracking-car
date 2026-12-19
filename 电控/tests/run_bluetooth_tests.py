from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="ackman-bt-") as folder:
    exe=Path(folder)/"bluetooth_test.exe"
    subprocess.run(["gcc","-std=c99","-Wall","-Wextra","-Werror","-I",str(root/"tests/bluetooth_stubs"),"-I",str(root/"Hardware"),str(root/"tests/test_bluetooth.c"),"-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
