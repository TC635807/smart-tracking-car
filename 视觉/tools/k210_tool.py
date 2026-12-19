#!/usr/bin/env python3
"""K210 (CanMV / MaixPy) 串口开发工具

支持命令:
  ports                     列出可用串口
  info                      检测 K210 连接、固件版本与文件系统信息
  run <file.py>             将脚本发送到 K210 内存中直接运行（实时查看串口输出，Ctrl+C 停止）
  upload <local> [remote]   上传文件到 K210（默认 /flash/main.py）
  ls [dir]                  列出 K210 文件系统目录（默认 /flash 和 /sd）
  rm <remote>               删除 K210 上的文件
  reset                     软重启 K210（重新执行 boot.py / main.py）
  repl                      打开简易交互式串口终端（Ctrl+] 退出）
  flash <file> [addr]       使用 kflash 烧录固件 (.bin/.kfpkg) 或模型 (.kmodel)
"""

import argparse
import base64
import os
import subprocess
import sys
import threading
import time
from typing import Optional

import serial
import serial.tools.list_ports

DEFAULT_BAUD = 115200


def detect_port(explicit_port: Optional[str] = None) -> str:
    if explicit_port and explicit_port.lower() != "auto":
        return explicit_port
    env_port = os.environ.get("K210_PORT")
    if env_port and env_port.lower() != "auto":
        return env_port

    ports = list(serial.tools.list_ports.comports())
    # 优先匹配常见 USB 转串口芯片（CH340 / CP210x / FTDI / USB Serial）
    keywords = ("CH340", "CH341", "CP210", "FTDI", "USB-SERIAL", "USB SERIAL", "UART")
    for p in ports:
        desc = f"{p.description} {p.hwid}".upper()
        if any(k in desc for k in keywords):
            return p.device

    raise RuntimeError(
        "未自动检测到 K210 串口（CH340/CP210x）。请检查 USB 连接或使用 --port COMx 指定。"
    )


class K210Serial:
    def __init__(self, port: str, baudrate: int = DEFAULT_BAUD, timeout: float = 0.2):
        self.port = port
        self.baudrate = baudrate
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = baudrate
        self.ser.timeout = timeout
        # 防止打开串口时 CH340 误触发 K210 硬件复位或 ISP 模式
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.open()
        time.sleep(0.05)

    def close(self):
        if self.ser and self.ser.is_open:
            self.ser.close()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()

    def _read_until(self, marker: bytes, timeout: float = 5.0) -> bytes:
        buf = bytearray()
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            chunk = self.ser.read(self.ser.in_waiting or 1)
            if chunk:
                buf.extend(chunk)
                if marker in buf:
                    return bytes(buf)
            else:
                time.sleep(0.01)
        return bytes(buf)

    def hardware_reset(self):
        """通过 CH340 DTR 引脚触发 K210 硬件复位并正常启动。"""
        self.ser.dtr = True
        self.ser.rts = False
        time.sleep(0.06)
        self.ser.dtr = False
        self.ser.rts = False

    def interrupt(self, wait_prompt: bool = False, timeout: float = 1.5) -> bool:
        """发送 Ctrl-C 打断当前运行的脚本。"""
        self.ser.reset_input_buffer()
        buf = bytearray()
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.ser.write(b"\x03")
            self.ser.flush()
            time.sleep(0.04)
            chunk = self.ser.read(self.ser.in_waiting or 1)
            if chunk:
                buf.extend(chunk)
                if b">>>" in buf:
                    return True
            if not wait_prompt and (time.monotonic() + timeout - deadline) > 0.25:
                break
        if wait_prompt:
            self.ser.write(b"\r\n")
            self.ser.flush()
            time.sleep(0.15)
            buf.extend(self.ser.read_all())
            return b">>>" in buf
        time.sleep(0.1)
        self.ser.read_all()
        return False

    def enter_raw_repl(self, timeout: float = 4.0):
        # 第一阶段：尝试直接打断进入 Raw REPL（不重启）
        got_prompt = self.interrupt(wait_prompt=True, timeout=1.0)
        if not got_prompt:
            # 第二阶段：DTR 硬件复位并在启动瞬间高频发 Ctrl-C 跳过 boot.py/main.py
            self.hardware_reset()
            got_prompt = self.interrupt(wait_prompt=True, timeout=2.5)

        self.ser.reset_input_buffer()
        self.ser.write(b"\r\x01")
        self.ser.flush()
        data = self._read_until(b"raw REPL; CTRL-B to exit\r\n>", timeout=timeout)
        if b"raw REPL" not in data:
            self.ser.write(b"\x02\r\x03\x03\r\x01")
            self.ser.flush()
            data = self._read_until(b"raw REPL; CTRL-B to exit\r\n>", timeout=2.0)
        if b"raw REPL" not in data:
            raise RuntimeError(
                f"无法进入 K210 Raw REPL（串口 {self.port}）。"
                f"收到数据: {data!r}。\n请确认：\n"
                "1) 没有其他串口软件/CanMV IDE 占用该串口；\n"
                "2) K210 已烧录 CanMV/MaixPy 固件且正常运行。"
            )

    def exit_raw_repl(self):
        self.ser.write(b"\r\x02")
        self.ser.flush()
        time.sleep(0.05)

    def exec_raw(self, code: str, stream: bool = False, timeout: float = 10.0):
        """在 Raw REPL 下执行代码，返回 (stdout, stderr)。"""
        payload = code.encode("utf-8")
        # 分块发送，避免 K210 UART FIFO 溢出
        chunk_size = 256
        for i in range(0, len(payload), chunk_size):
            self.ser.write(payload[i : i + chunk_size])
            self.ser.flush()
            time.sleep(0.015)

        self.ser.write(b"\x04")
        self.ser.flush()

        ok = self._read_until(b"OK", timeout=3.0)
        if b"OK" not in ok:
            raise RuntimeError(f"K210 未返回 OK，收到: {ok!r}")

        # 去掉 OK 前缀后剩余的字节
        idx = ok.find(b"OK")
        rest = ok[idx + 2 :]

        stdout_buf = bytearray()
        stderr_buf = bytearray()
        state = 0  # 0=stdout, 1=stderr, 2=done

        def process_bytes(data: bytes):
            nonlocal state
            for b in data:
                if state == 0:
                    if b == 0x04:
                        state = 1
                    else:
                        stdout_buf.append(b)
                        if stream:
                            sys.stdout.buffer.write(bytes([b]))
                            sys.stdout.buffer.flush()
                elif state == 1:
                    if b == 0x04:
                        state = 2
                    else:
                        stderr_buf.append(b)
                        if stream:
                            sys.stderr.buffer.write(bytes([b]))
                            sys.stderr.buffer.flush()

        process_bytes(rest)

        deadline = None if stream else (time.monotonic() + timeout)
        try:
            while state < 2:
                if deadline is not None and time.monotonic() > deadline:
                    raise TimeoutError("等待 K210 执行输出超时")
                chunk = self.ser.read(self.ser.in_waiting or 1)
                if chunk:
                    process_bytes(chunk)
                else:
                    time.sleep(0.01)
        except KeyboardInterrupt:
            if stream:
                print("\n[k210] 检测到 Ctrl+C，正在停止 K210 脚本...")
                self.interrupt()
                return bytes(stdout_buf), bytes(stderr_buf)
            raise

        # 读掉末尾的 '>'
        self._read_until(b">", timeout=0.5)
        return bytes(stdout_buf), bytes(stderr_buf)


def cmd_ports(_args):
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print("未检测到任何串口设备。")
        return
    for p in ports:
        print(f"{p.device:<8} | {p.description} | {p.hwid}")


def cmd_info(args):
    port = detect_port(args.port)
    print(f"[k210] 正在连接 {port} ({args.baud} bps)...")
    with K210Serial(port, args.baud) as dev:
        dev.enter_raw_repl()
        probe = """
import sys, os, gc
print("PLATFORM:", sys.platform)
print("VERSION:", sys.version)
try:
    print("IMPL:", sys.implementation)
except Exception:
    pass
print("MEM_FREE:", gc.mem_free(), "bytes")
for d in ("/", "/flash", "/sd"):
    try:
        print("DIR", d, ":", os.listdir(d))
    except Exception as e:
        print("DIR", d, ": <不可用>")
"""
        out, err = dev.exec_raw(probe, timeout=5.0)
        dev.exit_raw_repl()
        print(out.decode("utf-8", errors="replace").strip())
        if err:
            print("[stderr]", err.decode("utf-8", errors="replace").strip(), file=sys.stderr)


def cmd_run(args):
    if not os.path.isfile(args.file):
        print(f"错误: 找不到文件 {args.file}", file=sys.stderr)
        sys.exit(1)
    port = detect_port(args.port)
    with open(args.file, "r", encoding="utf-8") as f:
        code = f.read()

    print(f"[k210] 连接 {port} -> 运行 {args.file}（按 Ctrl+C 停止）")
    with K210Serial(port, args.baud) as dev:
        dev.enter_raw_repl()
        _, err = dev.exec_raw(code, stream=True)
        dev.exit_raw_repl()
        if err:
            sys.exit(1)


def cmd_upload(args):
    if not os.path.isfile(args.local):
        print(f"错误: 找不到本地文件 {args.local}", file=sys.stderr)
        sys.exit(1)

    remote = args.remote or "/flash/main.py"
    port = detect_port(args.port)
    with open(args.local, "rb") as f:
        data = f.read()

    print(f"[k210] 连接 {port} -> 上传 {args.local} ({len(data)} bytes) 到 {remote}")
    with K210Serial(port, args.baud) as dev:
        dev.enter_raw_repl()
        # 打开目标文件
        _, err = dev.exec_raw(f"import ubinascii\n_f = open({remote!r}, 'wb')\n")
        if err:
            raise RuntimeError(err.decode("utf-8", errors="replace"))

        chunk_size = 512
        total = len(data)
        for i in range(0, total, chunk_size):
            b64 = base64.b64encode(data[i : i + chunk_size]).decode("ascii")
            _, err = dev.exec_raw(f"_f.write(ubinascii.a2b_base64({b64!r}))\n")
            if err:
                raise RuntimeError(err.decode("utf-8", errors="replace"))
            done = min(i + chunk_size, total)
            pct = (done * 100 // total) if total else 100
            print(f"\r[k210] 上传进度: {done}/{total} bytes ({pct}%)", end="", flush=True)

        _, err = dev.exec_raw("_f.close()\ndel _f\nprint('UPLOAD_OK')\n")
        dev.exit_raw_repl()
        print()
        if err:
            raise RuntimeError(err.decode("utf-8", errors="replace"))
        print(f"[k210] 上传完成: {remote}")
        if args.reset:
            print("[k210] 正在软重启以运行新脚本...")
            dev.ser.write(b"\r\x04")
            dev.ser.flush()


def cmd_ls(args):
    port = detect_port(args.port)
    target = args.dir
    with K210Serial(port, args.baud) as dev:
        dev.enter_raw_repl()
        if target:
            code = f"import os\nfor name in os.listdir({target!r}):\n    p = {target!r}.rstrip('/') + '/' + name\n    try:\n        st = os.stat(p)\n        print(f'{{name:<28}} {{st[6]:>10}} bytes')\n    except Exception:\n        print(name)\n"
        else:
            code = """
import os
for d in ('/flash', '/sd'):
    try:
        items = os.listdir(d)
        print(f'=== {d} ===')
        for name in items:
            p = d + '/' + name
            try:
                st = os.stat(p)
                print(f'  {name:<26} {st[6]:>10} bytes')
            except Exception:
                print(' ', name)
    except Exception:
        print(f'=== {d} (未挂载) ===')
"""
        out, err = dev.exec_raw(code)
        dev.exit_raw_repl()
        print(out.decode("utf-8", errors="replace").strip())
        if err:
            print(err.decode("utf-8", errors="replace"), file=sys.stderr)


def cmd_rm(args):
    port = detect_port(args.port)
    with K210Serial(port, args.baud) as dev:
        dev.enter_raw_repl()
        _, err = dev.exec_raw(f"import os\nos.remove({args.remote!r})\n")
        dev.exit_raw_repl()
        if err:
            print(err.decode("utf-8", errors="replace"), file=sys.stderr)
            sys.exit(1)
        print(f"[k210] 已删除 {args.remote}")


def cmd_reset(args):
    port = detect_port(args.port)
    with K210Serial(port, args.baud) as dev:
        dev.hardware_reset()
        print(f"[k210] 已向 {port} 发送硬件复位信号 (DTR)。")


def cmd_repl(args):
    port = detect_port(args.port)
    print(f"[k210] 已打开串口终端 {port} ({args.baud} bps)。按 Ctrl+C 停止板子脚本，按 Ctrl+] 退出终端。")
    with K210Serial(port, args.baud, timeout=0.05) as dev:
        stop_evt = threading.Event()

        def reader():
            while not stop_evt.is_set():
                try:
                    data = dev.ser.read(dev.ser.in_waiting or 1)
                    if data:
                        sys.stdout.buffer.write(data)
                        sys.stdout.buffer.flush()
                except Exception:
                    break

        t = threading.Thread(target=reader, daemon=True)
        t.start()

        if os.name == "nt":
            import msvcrt

            try:
                while True:
                    if msvcrt.kbhit():
                        ch = msvcrt.getch()
                        if ch == b"\x1d":  # Ctrl+]
                            break
                        dev.ser.write(ch)
                        dev.ser.flush()
                    else:
                        time.sleep(0.01)
            finally:
                stop_evt.set()
        else:
            try:
                while True:
                    line = sys.stdin.readline()
                    if not line:
                        break
                    dev.ser.write(line.encode("utf-8"))
                    dev.ser.flush()
            except KeyboardInterrupt:
                pass
            finally:
                stop_evt.set()
    print("\n[k210] 已退出串口终端。")


def cmd_flash(args):
    if not os.path.isfile(args.file):
        print(f"错误: 找不到烧录文件 {args.file}", file=sys.stderr)
        sys.exit(1)
    port = detect_port(args.port)
    cmd = [sys.executable, "-m", "kflash", "-p", port, "-b", str(args.flash_baud), "-t"]
    if args.address:
        cmd.extend(["-a", args.address])
    cmd.append(args.file)
    print("[k210] 执行烧录命令:", " ".join(cmd))
    res = subprocess.run(cmd)
    sys.exit(res.returncode)


def main():
    parser = argparse.ArgumentParser(description="K210 (CanMV / MaixPy) 串口开发工具")
    parser.add_argument("-p", "--port", default="auto", help="串口号，例如 COM7（默认自动识别 CH340）")
    parser.add_argument("-b", "--baud", type=int, default=DEFAULT_BAUD, help="REPL 波特率（默认 115200）")

    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("ports", help="列出所有串口").set_defaults(func=cmd_ports)
    sub.add_parser("info", help="读取 K210 设备和固件信息").set_defaults(func=cmd_info)

    p_run = sub.add_parser("run", help="直接在 K210 RAM 中运行本地脚本")
    p_run.add_argument("file", help="本地 .py 文件路径")
    p_run.set_defaults(func=cmd_run)

    p_up = sub.add_parser("upload", help="上传本地文件到 K210")
    p_up.add_argument("local", help="本地文件路径")
    p_up.add_argument("remote", nargs="?", default="/flash/main.py", help="K210 目标路径（默认 /flash/main.py）")
    p_up.add_argument("--reset", action="store_true", help="上传完成后自动软重启")
    p_up.set_defaults(func=cmd_upload)

    p_ls = sub.add_parser("ls", help="查看 K210 目录文件")
    p_ls.add_argument("dir", nargs="?", default=None, help="目录路径，例如 /flash 或 /sd")
    p_ls.set_defaults(func=cmd_ls)

    p_rm = sub.add_parser("rm", help="删除 K210 上的文件")
    p_rm.add_argument("remote", help="K210 文件路径")
    p_rm.set_defaults(func=cmd_rm)

    sub.add_parser("reset", help="软重启 K210").set_defaults(func=cmd_reset)
    sub.add_parser("repl", help="打开串口交互终端").set_defaults(func=cmd_repl)

    p_flash = sub.add_parser("flash", help="烧录固件(.bin/.kfpkg)或模型(.kmodel)")
    p_flash.add_argument("file", help="固件或模型文件路径")
    p_flash.add_argument("-a", "--address", default=None, help="烧录地址，如 0x300000（烧录 .kmodel 时使用）")
    p_flash.add_argument("--flash-baud", type=int, default=1500000, help="烧录波特率（默认 1500000）")
    p_flash.set_defaults(func=cmd_flash)

    args = parser.parse_args()
    try:
        args.func(args)
    except Exception as e:
        print(f"[k210] 错误: {e}", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
