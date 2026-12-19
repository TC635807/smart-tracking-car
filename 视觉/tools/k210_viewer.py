#!/usr/bin/env python3
"""K210 CanMV 风格实时画面预览 + LAB 颜色阈值拾取器

通过串口接收 K210 摄像头 JPEG 帧，在本地浏览器中实时显示画面，
支持鼠标框选区域自动计算 K210 LAB 阈值，以及实时二值化滑块调试。
"""

import argparse
import base64
import http.server
import json
import os
import socketserver
import sys
import threading
import time
import webbrowser

# 复用同目录下的 k210_tool 串口封装
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from k210_tool import DEFAULT_BAUD, K210Serial, detect_port

K210_STREAM_SCRIPT = r"""
import lcd, sensor, utime, ubinascii, gc

lcd.init()
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QQVGA)
sensor.skip_frames(time=400)

clock = utime.clock()
print("STREAM_READY")
while True:
    clock.tick()
    img = sensor.snapshot()
    lcd.display(img)
    jpg = img.compressed(quality=50)
    b64 = ubinascii.b2a_base64(jpg.to_bytes()).strip()
    del jpg
    print("@@FRAME@@" + b64.decode() + "@@FPS@@%.1f@@END@@" % clock.fps())
    gc.collect()
"""

HTML_PAGE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8" />
<title>K210 视觉预览 &amp; LAB 阈值编辑器</title>
<style>
  :root { --bg: #1e1e1e; --card: #252526; --border: #3c3c3c; --text: #e0e0e0; --accent: #4ec9b0; }
  * { box-sizing: border-box; }
  body { margin: 0; padding: 16px; background: var(--bg); color: var(--text); font-family: "Segoe UI", system-ui, sans-serif; }
  h2 { margin: 0 0 12px; font-size: 18px; display: flex; align-items: center; gap: 12px; }
  .badge { font-size: 12px; padding: 2px 8px; border-radius: 10px; background: #2d4f43; color: var(--accent); }
  .grid { display: grid; grid-template-columns: 1fr 1fr; gap: 16px; max-width: 1120px; }
  .card { background: var(--card); border: 1px solid var(--border); border-radius: 8px; padding: 14px; }
  .card h3 { margin: 0 0 10px; font-size: 14px; color: #9cdcfe; display: flex; justify-content: space-between; }
  .canvas-wrap { position: relative; width: 100%; aspect-ratio: 4/3; background: #111; border-radius: 6px; overflow: hidden; cursor: crosshair; }
  canvas { width: 100%; height: 100%; display: block; image-rendering: pixelated; }
  .toolbar { display: flex; gap: 8px; flex-wrap: wrap; margin-top: 10px; }
  button { background: #0e639c; color: #fff; border: none; border-radius: 4px; padding: 6px 12px; cursor: pointer; font-size: 13px; }
  button:hover { background: #1177bb; }
  button.secondary { background: #3a3d41; }
  button.secondary:hover { background: #4c5055; }
  .sliders { display: grid; grid-template-columns: 1fr 1fr; gap: 8px 14px; margin-top: 10px; }
  .slider-row { display: flex; flex-direction: column; font-size: 12px; }
  .slider-row label { display: flex; justify-content: space-between; margin-bottom: 2px; }
  input[type=range] { width: 100%; accent-color: var(--accent); }
  .code-box { margin-top: 12px; background: #141414; border: 1px solid var(--border); border-radius: 6px; padding: 10px; font-family: Consolas, monospace; font-size: 13px; color: #dcdcaa; display: flex; justify-content: space-between; align-items: center; gap: 8px; }
  .tip { font-size: 12px; color: #999; margin-top: 8px; line-height: 1.5; }
</style>
</head>
<body>
  <h2>K210 实时视觉工作台 <span id="status" class="badge">连接中...</span> <span id="fps" class="badge">FPS: --</span></h2>
  <div class="grid">
    <div class="card">
      <h3><span>原图（鼠标拖拽框选即可自动拾取 LAB 阈值）</span><span id="res">160×120</span></h3>
      <div class="canvas-wrap"><canvas id="srcCanvas" width="160" height="120"></canvas></div>
      <div class="toolbar">
        <button id="btnPause">暂停画面</button>
        <button class="secondary" id="btnReset">重置阈值</button>
        <button class="secondary" id="btnSnap">保存当前帧 PNG</button>
      </div>
      <div class="tip">提示：在左侧画面上按住鼠标左键框选目标颜色（如黑线、红色标志），右侧会自动更新 LAB 阈值并实时二值化预览。</div>
    </div>
    <div class="card">
      <h3><span>二值化预览（白色 = 命中阈值）</span><span id="hitRatio">命中: 0%</span></h3>
      <div class="canvas-wrap"><canvas id="binCanvas" width="160" height="120"></canvas></div>
      <div class="sliders">
        <div class="slider-row"><label><span>L Min (亮度下限)</span><b id="vLmin">0</b></label><input id="lMin" type="range" min="0" max="100" value="0"></div>
        <div class="slider-row"><label><span>L Max (亮度上限)</span><b id="vLmax">45</b></label><input id="lMax" type="range" min="0" max="100" value="45"></div>
        <div class="slider-row"><label><span>A Min (绿-红下限)</span><b id="vAmin">-128</b></label><input id="aMin" type="range" min="-128" max="127" value="-128"></div>
        <div class="slider-row"><label><span>A Max (绿-红上限)</span><b id="vAmax">127</b></label><input id="aMax" type="range" min="-128" max="127" value="127"></div>
        <div class="slider-row"><label><span>B Min (蓝-黄下限)</span><b id="vBmin">-128</b></label><input id="bMin" type="range" min="-128" max="127" value="-128"></div>
        <div class="slider-row"><label><span>B Max (蓝-黄上限)</span><b id="vBmax">127</b></label><input id="bMax" type="range" min="-128" max="127" value="127"></div>
      </div>
      <div class="code-box">
        <span id="threshCode">THRESHOLD = (0, 45, -128, 127, -128, 127)</span>
        <button id="btnCopy">复制阈值</button>
      </div>
    </div>
  </div>
<script>
const srcCanvas = document.getElementById('srcCanvas');
const srcCtx = srcCanvas.getContext('2d', { willReadFrequently: true });
const binCanvas = document.getElementById('binCanvas');
const binCtx = binCanvas.getContext('2d');
const statusEl = document.getElementById('status');
const fpsEl = document.getElementById('fps');
const hitEl = document.getElementById('hitRatio');
const codeEl = document.getElementById('threshCode');

const sliders = {
  lMin: document.getElementById('lMin'), lMax: document.getElementById('lMax'),
  aMin: document.getElementById('aMin'), aMax: document.getElementById('aMax'),
  bMin: document.getElementById('bMin'), bMax: document.getElementById('bMax'),
};
const labels = {
  lMin: document.getElementById('vLmin'), lMax: document.getElementById('vLmax'),
  aMin: document.getElementById('vAmin'), aMax: document.getElementById('vAmax'),
  bMin: document.getElementById('vBmin'), bMax: document.getElementById('vBmax'),
};

let paused = false;
let lastImageData = null;
let dragStart = null, dragRect = null;

function rgb2lab(r, g, b) {
  let R = r / 255, G = g / 255, B = b / 255;
  R = R > 0.04045 ? Math.pow((R + 0.055) / 1.055, 2.4) : R / 12.92;
  G = G > 0.04045 ? Math.pow((G + 0.055) / 1.055, 2.4) : G / 12.92;
  B = B > 0.04045 ? Math.pow((B + 0.055) / 1.055, 2.4) : B / 12.92;
  let x = (R * 0.4124 + G * 0.3576 + B * 0.1805) / 0.95047;
  let y = (R * 0.2126 + G * 0.7152 + B * 0.0722) / 1.00000;
  let z = (R * 0.0193 + G * 0.1192 + B * 0.9505) / 1.08883;
  const f = v => v > 0.008856 ? Math.cbrt(v) : (7.787 * v) + 16 / 116;
  x = f(x); y = f(y); z = f(z);
  return [Math.round(116 * y - 16), Math.round(500 * (x - y)), Math.round(200 * (y - z))];
}

function getThresh() {
  return [
    +sliders.lMin.value, +sliders.lMax.value,
    +sliders.aMin.value, +sliders.aMax.value,
    +sliders.bMin.value, +sliders.bMax.value,
  ];
}

function syncUI() {
  for (const k of Object.keys(sliders)) labels[k].textContent = sliders[k].value;
  const t = getThresh();
  codeEl.textContent = `THRESHOLD = (${t.join(', ')})`;
  renderBinary();
}

for (const k of Object.keys(sliders)) sliders[k].addEventListener('input', syncUI);

function renderBinary() {
  if (!lastImageData) return;
  const [lMin, lMax, aMin, aMax, bMin, bMax] = getThresh();
  const w = lastImageData.width, h = lastImageData.height;
  const src = lastImageData.data;
  const out = binCtx.createImageData(w, h);
  const dst = out.data;
  let hits = 0;
  for (let i = 0; i < src.length; i += 4) {
    const [L, A, B] = rgb2lab(src[i], src[i+1], src[i+2]);
    const ok = L >= lMin && L <= lMax && A >= aMin && A <= aMax && B >= bMin && B <= bMax;
    const v = ok ? 255 : 0;
    if (ok) hits++;
    dst[i] = dst[i+1] = dst[i+2] = v; dst[i+3] = 255;
  }
  binCtx.putImageData(out, 0, 0);
  hitEl.textContent = `命中: ${(hits * 100 / (w * h)).toFixed(1)}%`;
}

function canvasPos(e) {
  const r = srcCanvas.getBoundingClientRect();
  return {
    x: Math.max(0, Math.min(srcCanvas.width - 1, Math.floor((e.clientX - r.left) * srcCanvas.width / r.width))),
    y: Math.max(0, Math.min(srcCanvas.height - 1, Math.floor((e.clientY - r.top) * srcCanvas.height / r.height))),
  };
}

srcCanvas.addEventListener('mousedown', e => { dragStart = canvasPos(e); dragRect = null; });
srcCanvas.addEventListener('mousemove', e => {
  if (!dragStart) return;
  const p = canvasPos(e);
  dragRect = { x: Math.min(dragStart.x, p.x), y: Math.min(dragStart.y, p.y), w: Math.abs(p.x - dragStart.x) + 1, h: Math.abs(p.y - dragStart.y) + 1 };
});
srcCanvas.addEventListener('mouseup', () => {
  if (dragRect && lastImageData) {
    const { x, y, w, h } = dragRect;
    const data = lastImageData.data, W = lastImageData.width;
    let lMin=100, lMax=0, aMin=127, aMax=-128, bMin=127, bMax=-128;
    for (let yy = y; yy < y + h; yy++) {
      for (let xx = x; xx < x + w; xx++) {
        const idx = (yy * W + xx) * 4;
        const [L, A, B] = rgb2lab(data[idx], data[idx+1], data[idx+2]);
        if (L < lMin) lMin = L; if (L > lMax) lMax = L;
        if (A < aMin) aMin = A; if (A > aMax) aMax = A;
        if (B < bMin) bMin = B; if (B > bMax) bMax = B;
      }
    }
    sliders.lMin.value = Math.max(0, lMin - 5);
    sliders.lMax.value = Math.min(100, lMax + 5);
    sliders.aMin.value = Math.max(-128, aMin - 8);
    sliders.aMax.value = Math.min(127, aMax + 8);
    sliders.bMin.value = Math.max(-128, bMin - 8);
    sliders.bMax.value = Math.min(127, bMax + 8);
    syncUI();
  }
  dragStart = null;
});

document.getElementById('btnPause').onclick = e => {
  paused = !paused;
  e.target.textContent = paused ? '继续画面' : '暂停画面';
};
document.getElementById('btnReset').onclick = () => {
  sliders.lMin.value = 0; sliders.lMax.value = 45;
  sliders.aMin.value = -128; sliders.aMax.value = 127;
  sliders.bMin.value = -128; sliders.bMax.value = 127;
  dragRect = null;
  syncUI();
};
document.getElementById('btnCopy').onclick = () => {
  navigator.clipboard.writeText(codeEl.textContent);
  document.getElementById('btnCopy').textContent = '已复制!';
  setTimeout(() => document.getElementById('btnCopy').textContent = '复制阈值', 1200);
};
document.getElementById('btnSnap').onclick = () => {
  const a = document.createElement('a');
  a.download = 'k210_frame.png';
  a.href = srcCanvas.toDataURL('image/png');
  a.click();
};

const imgObj = new Image();
let lastSeq = -1;
imgObj.onload = () => {
  if (srcCanvas.width !== imgObj.width || srcCanvas.height !== imgObj.height) {
    srcCanvas.width = binCanvas.width = imgObj.width;
    srcCanvas.height = binCanvas.height = imgObj.height;
    document.getElementById('res').textContent = `${imgObj.width}×${imgObj.height}`;
  }
  srcCtx.drawImage(imgObj, 0, 0);
  lastImageData = srcCtx.getImageData(0, 0, srcCanvas.width, srcCanvas.height);
  if (dragRect) {
    srcCtx.strokeStyle = '#00ff88';
    srcCtx.lineWidth = 1.5;
    srcCtx.strokeRect(dragRect.x, dragRect.y, dragRect.w, dragRect.h);
  }
  renderBinary();
};

async function poll() {
  if (!paused) {
    try {
      const res = await fetch('/frame?since=' + lastSeq);
      const data = await res.json();
      statusEl.textContent = data.status;
      if (data.fps) fpsEl.textContent = 'FPS: ' + data.fps;
      if (data.seq !== lastSeq && data.jpeg_b64) {
        lastSeq = data.seq;
        imgObj.src = 'data:image/jpeg;base64,' + data.jpeg_b64;
      }
    } catch (err) {
      statusEl.textContent = '连接断开';
    }
  }
  setTimeout(poll, 120);
}
syncUI();
poll();
</script>
</body>
</html>
"""


class FrameState:
    def __init__(self):
        self.lock = threading.Lock()
        self.jpeg_b64 = ""
        self.fps = ""
        self.seq = 0
        self.status = "正在连接 K210..."
        self.stop_event = threading.Event()


def serial_worker(port: str, baud: int, state: FrameState):
    try:
        with K210Serial(port, baud, timeout=0.1) as dev:
            with state.lock:
                state.status = f"已连接 {port}，启动推流..."
            dev.enter_raw_repl()

            payload = K210_STREAM_SCRIPT.encode("utf-8")
            for i in range(0, len(payload), 256):
                dev.ser.write(payload[i : i + 256])
                dev.ser.flush()
                time.sleep(0.015)
            dev.ser.write(b"\x04")
            dev.ser.flush()

            buf = bytearray()
            while not state.stop_event.is_set():
                chunk = dev.ser.read(dev.ser.in_waiting or 1)
                if not chunk:
                    continue
                buf.extend(chunk)
                while b"@@END@@" in buf:
                    end_idx = buf.find(b"@@END@@")
                    packet = bytes(buf[:end_idx])
                    del buf[: end_idx + 7]
                    start_idx = packet.find(b"@@FRAME@@")
                    if start_idx == -1:
                        continue
                    body = packet[start_idx + 9 :]
                    fps_idx = body.find(b"@@FPS@@")
                    if fps_idx != -1:
                        b64_bytes = body[:fps_idx].strip()
                        fps_str = body[fps_idx + 7 :].decode("ascii", errors="ignore").strip()
                    else:
                        b64_bytes = body.strip()
                        fps_str = ""
                    # 校验 base64 合法性
                    try:
                        base64.b64decode(b64_bytes, validate=True)
                    except Exception:
                        continue
                    with state.lock:
                        state.jpeg_b64 = b64_bytes.decode("ascii")
                        state.fps = fps_str
                        state.seq += 1
                        state.status = f"实时推流中 ({port})"
            dev.interrupt()
            dev.exit_raw_repl()
    except Exception as e:
        with state.lock:
            state.status = f"串口错误: {e}"
        print(f"[viewer] 错误: {e}", file=sys.stderr)


def make_handler(state: FrameState):
    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            pass

        def do_GET(self):
            if self.path.startswith("/frame"):
                with state.lock:
                    payload = json.dumps(
                        {
                            "status": state.status,
                            "fps": state.fps,
                            "seq": state.seq,
                            "jpeg_b64": state.jpeg_b64,
                        }
                    ).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(payload)
            else:
                body = HTML_PAGE.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.end_headers()
                self.wfile.write(body)

    return Handler


def main():
    parser = argparse.ArgumentParser(description="K210 实时画面预览 + LAB 阈值编辑器")
    parser.add_argument("-p", "--port", default="auto", help="串口号（默认自动识别 CH340）")
    parser.add_argument("-b", "--baud", type=int, default=DEFAULT_BAUD, help="波特率（默认 115200）")
    parser.add_argument("--http-port", type=int, default=8765, help="本地预览端口（默认 8765）")
    parser.add_argument("--no-browser", action="store_true", help="不自动打开浏览器")
    parser.add_argument("--stdio", action="store_true", help="以 JSON 行模式通过 stdout 输出帧（供 VS Code 扩展使用）")
    args = parser.parse_args()

    port = detect_port(args.port)
    state = FrameState()

    t = threading.Thread(target=serial_worker, args=(port, args.baud, state), daemon=True)
    t.start()

    if args.stdio:
        last_seq = -1
        last_status = ""
        try:
            while True:
                with state.lock:
                    cur_seq = state.seq
                    cur_status = state.status
                    cur_fps = state.fps
                    cur_jpg = state.jpeg_b64
                if cur_seq != last_seq or cur_status != last_status:
                    last_seq = cur_seq
                    last_status = cur_status
                    print(
                        json.dumps(
                            {
                                "status": cur_status,
                                "fps": cur_fps,
                                "seq": cur_seq,
                                "jpeg_b64": cur_jpg,
                            },
                            ensure_ascii=False,
                        ),
                        flush=True,
                    )
                time.sleep(0.05)
        except KeyboardInterrupt:
            state.stop_event.set()
            t.join(timeout=2.0)
        return

    url = f"http://127.0.0.1:{args.http_port}"
    print(f"[viewer] K210 实时视觉工作台已启动: {url} （按 Ctrl+C 停止并释放串口）")

    socketserver.TCPServer.allow_reuse_address = True
    with socketserver.TCPServer(("127.0.0.1", args.http_port), make_handler(state)) as httpd:
        if not args.no_browser:
            threading.Timer(0.6, lambda: webbrowser.open(url)).start()
        try:
            httpd.serve_forever()
        except KeyboardInterrupt:
            print("\n[viewer] 正在停止推流并释放 K210 串口...")
            state.stop_event.set()
            t.join(timeout=2.0)


if __name__ == "__main__":
    main()
