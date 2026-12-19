from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="ackman-oled-") as folder:
 exe=Path(folder)/"oled_test.exe"
 subprocess.run(["gcc","-std=c99","-Wall","-Wextra","-Werror","-I",str(root/"tests/oled_stubs"),"-I",str(root/"Hardware"),str(root/"tests/test_oled.c"),"-o",str(exe)],check=True)
 subprocess.run([str(exe),str(Path(folder)/"screen.pgm")],check=True)
 try:
  from PIL import Image
 except ImportError:
  pass  # Optional preview; C assertions do not require Pillow.
 else:
  from io import BytesIO
  with Image.open(BytesIO((Path(folder)/"screen.pgm").read_bytes())) as image:
   image.resize((768,384),Image.Resampling.NEAREST).save(root/"tests/oled-preview.png")
