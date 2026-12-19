const vscode = require("vscode");
const path = require("path");
const fs = require("fs");
const cp = require("child_process");

let k210Terminal = null;
let viewerPanel = null;
let viewerProc = null;

function resolveEnv() {
  const cfg = vscode.workspace.getConfiguration("k210Studio");
  const port = cfg.get("port", "auto") || "auto";
  const candidates = [];

  if (vscode.workspace.workspaceFolders) {
    for (const folder of vscode.workspace.workspaceFolders) {
      candidates.push(folder.uri.fsPath);
      candidates.push(path.join(folder.uri.fsPath, "视觉"));
    }
  }
  const configuredDir = cfg.get("projectDir", "D:\\智能循迹小车\\视觉");
  if (configuredDir) candidates.push(configuredDir);

  for (const dir of candidates) {
    const tool = path.join(dir, "tools", "k210_tool.py");
    const viewer = path.join(dir, "tools", "k210_viewer.py");
    const py = path.join(dir, ".venv", "Scripts", "python.exe");
    if (fs.existsSync(tool) && fs.existsSync(py)) {
      return { dir, py, tool, viewer, port };
    }
  }
  throw new Error(
    "未找到 K210 工具环境（.venv 与 tools/k210_tool.py），请在设置中检查 k210Studio.projectDir。"
  );
}

function stopViewerProcess() {
  if (viewerProc) {
    try {
      viewerProc.kill();
    } catch (_) {}
    viewerProc = null;
  }
}

function getTerminal() {
  if (!k210Terminal || k210Terminal.exitStatus !== undefined) {
    k210Terminal = vscode.window.createTerminal({ name: "K210 Studio" });
  }
  return k210Terminal;
}

function psQuote(s) {
  return `'${String(s).replace(/'/g, "''")}'`;
}

function runInTerminal(args) {
  const env = resolveEnv();
  // 如果实时预览正在占用串口，自动先停止释放
  if (viewerProc) {
    stopViewerProcess();
    if (viewerPanel) {
      viewerPanel.webview.postMessage({ status: "已暂停推流（串口已让出给运行/烧录任务）" });
    }
  }
  const term = getTerminal();
  term.show(true);
  // 若终端里之前有正在运行的脚本，先发 Ctrl+C 停止
  term.sendText("\x03", false);
  const fullArgs = ["--port", env.port, ...args];
  const cmd = `& ${psQuote(env.py)} ${psQuote(env.tool)} ${fullArgs.map(psQuote).join(" ")}`;
  setTimeout(() => term.sendText(cmd, true), 120);
}

function execToolCapture(args) {
  const env = resolveEnv();
  stopViewerProcess();
  return new Promise((resolve, reject) => {
    const fullArgs = [env.tool, "--port", env.port, ...args];
    cp.execFile(env.py, fullArgs, { timeout: 12000, windowsHide: true }, (err, stdout, stderr) => {
      if (err) {
        reject(new Error((stderr || stdout || err.message).trim()));
      } else {
        resolve(stdout);
      }
    });
  });
}

function getActivePythonFile() {
  const editor = vscode.window.activeTextEditor;
  if (!editor) {
    vscode.window.showWarningMessage("请先在编辑器中打开一个 K210 Python (.py) 文件。");
    return null;
  }
  const doc = editor.document;
  if (doc.isUntitled) {
    vscode.window.showWarningMessage("请先保存当前文件再运行或烧录。");
    return null;
  }
  if (doc.isDirty) {
    doc.save();
  }
  return doc.uri.fsPath;
}

// ==================== 侧边栏：控制面板 Webview ====================
class ControlViewProvider {
  constructor() {
    this._view = null;
  }

  resolveWebviewView(webviewView) {
    this._view = webviewView;
    webviewView.webview.options = { enableScripts: true };
    webviewView.webview.html = this._getHtml();

    webviewView.webview.onDidReceiveMessage(async (msg) => {
      if (msg.cmd === "setPort") {
        const cfg = vscode.workspace.getConfiguration("k210Studio");
        await cfg.update("port", msg.port || "auto", vscode.ConfigurationTarget.Global);
        vscode.window.showInformationMessage(`K210 串口已设置为: ${msg.port || "auto"}`);
      } else if (msg.cmd) {
        vscode.commands.executeCommand(msg.cmd);
      }
    });

    this.updateState();
  }

  updateState() {
    if (!this._view) return;
    const editor = vscode.window.activeTextEditor;
    const fileName = editor ? path.basename(editor.document.uri.fsPath) : "未打开文件";
    const port = vscode.workspace.getConfiguration("k210Studio").get("port", "auto");
    this._view.webview.postMessage({ type: "state", fileName, port });
  }

  _getHtml() {
    return `<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8" />
<style>
  body { font-family: var(--vscode-font-family); color: var(--vscode-foreground); padding: 10px; margin: 0; }
  .meta { font-size: 12px; opacity: 0.85; margin-bottom: 10px; padding: 8px; border-radius: 6px; background: var(--vscode-editorWidget-background); border: 1px solid var(--vscode-widget-border); }
  .meta b { color: var(--vscode-textLink-foreground); word-break: break-all; }
  .row { display: flex; gap: 6px; align-items: center; margin-top: 6px; }
  input { flex: 1; background: var(--vscode-input-background); color: var(--vscode-input-foreground); border: 1px solid var(--vscode-input-border); border-radius: 4px; padding: 4px 6px; font-size: 12px; }
  .btn-group { display: flex; flex-direction: column; gap: 7px; }
  button { width: 100%; text-align: left; padding: 8px 10px; border: none; border-radius: 5px; cursor: pointer; font-size: 13px; font-weight: 500;
    background: var(--vscode-button-background); color: var(--vscode-button-foreground); display: flex; align-items: center; gap: 8px; }
  button:hover { background: var(--vscode-button-hoverBackground); }
  button.secondary { background: var(--vscode-button-secondaryBackground); color: var(--vscode-button-secondaryForeground); }
  button.secondary:hover { background: var(--vscode-button-secondaryHoverBackground); }
  button.small { width: auto; padding: 4px 8px; font-size: 12px; }
  .hint { font-size: 11px; opacity: 0.7; margin-top: 10px; line-height: 1.5; }
</style>
</head>
<body>
  <div class="meta">
    <div>当前脚本：<b id="fileName">未打开文件</b></div>
    <div class="row">
      <span>串口：</span>
      <input id="portInput" value="auto" placeholder="auto 或 COM7" />
      <button class="small secondary" id="savePort">保存</button>
    </div>
  </div>
  <div class="btn-group">
    <button data-cmd="k210Studio.runCurrent">▶ 运行当前脚本（内存调试）</button>
    <button data-cmd="k210Studio.uploadMain">⬆ 烧录为开机自启 (/flash/main.py)</button>
    <button data-cmd="k210Studio.openViewer">📷 实时画面预览 &amp; LAB 阈值</button>
    <button class="secondary" data-cmd="k210Studio.openRepl">💻 打开串口交互终端 (REPL)</button>
    <button class="secondary" data-cmd="k210Studio.reset">🔄 硬件复位重启</button>
    <button class="secondary" data-cmd="k210Studio.flashFirmware">🔥 烧录固件 / .kmodel 模型</button>
  </div>
  <div class="hint">
    • “运行当前脚本”仅在 RAM 中运行，不覆盖板载 main.py。<br/>
    • “烧录为开机自启”会写入 /flash/main.py 并自动重启。
  </div>
<script>
  const vscode = acquireVsCodeApi();
  document.querySelectorAll('button[data-cmd]').forEach(btn => {
    btn.addEventListener('click', () => vscode.postMessage({ cmd: btn.dataset.cmd }));
  });
  document.getElementById('savePort').addEventListener('click', () => {
    vscode.postMessage({ cmd: 'setPort', port: document.getElementById('portInput').value.trim() || 'auto' });
  });
  window.addEventListener('message', e => {
    if (e.data && e.data.type === 'state') {
      document.getElementById('fileName').textContent = e.data.fileName;
      document.getElementById('portInput').value = e.data.port;
    }
  });
</script>
</body>
</html>`;
  }
}

// ==================== 侧边栏：板载文件浏览器 ====================
class K210FilesProvider {
  constructor() {
    this._onDidChangeTreeData = new vscode.EventEmitter();
    this.onDidChangeTreeData = this._onDidChangeTreeData.event;
    this.items = [
      { label: "点击右上角刷新图标读取板载文件", isHint: true },
    ];
  }

  async refresh() {
    this.items = [{ label: "正在读取 K210 文件系统...", isHint: true }];
    this._onDidChangeTreeData.fire();
    try {
      const out = await execToolCapture(["ls"]);
      const parsed = [];
      let currentDir = "/flash";
      for (const rawLine of out.split(/\r?\n/)) {
        const line = rawLine.trim();
        if (!line) continue;
        const dirMatch = line.match(/^===\s*(\/\S+)\s*===$/);
        if (dirMatch) {
          currentDir = dirMatch[1];
          continue;
        }
        if (line.includes("未挂载")) continue;
        const fileMatch = line.match(/^(.+?)\s+(\d+)\s+bytes$/);
        if (fileMatch) {
          const name = fileMatch[1].trim();
          const size = Number(fileMatch[2]);
          parsed.push({
            label: name,
            description: `${currentDir} · ${size} B`,
            remotePath: `${currentDir}/${name}`,
            isHint: false,
          });
        }
      }
      this.items = parsed.length
        ? parsed
        : [{ label: "（未发现文件）", isHint: true }];
    } catch (err) {
      this.items = [{ label: `读取失败: ${err.message}`, isHint: true }];
    }
    this._onDidChangeTreeData.fire();
  }

  getTreeItem(el) {
    const item = new vscode.TreeItem(el.label, vscode.TreeItemCollapsibleState.None);
    if (el.description) item.description = el.description;
    if (!el.isHint) {
      item.contextValue = "k210File";
      item.iconPath = new vscode.ThemeIcon("file-code");
      item.tooltip = el.remotePath;
    } else {
      item.iconPath = new vscode.ThemeIcon("info");
    }
    return item;
  }

  getChildren() {
    return this.items;
  }
}

// ==================== 内置 Webview：实时画面预览 & LAB 阈值 ====================
function openViewerPanel() {
  const env = resolveEnv();
  if (viewerPanel) {
    viewerPanel.reveal(vscode.ViewColumn.Beside);
  } else {
    viewerPanel = vscode.window.createWebviewPanel(
      "k210Viewer",
      "K210 实时预览 & LAB 阈值",
      vscode.ViewColumn.Beside,
      { enableScripts: true, retainContextWhenHidden: true }
    );
    viewerPanel.webview.html = getViewerHtml();
    viewerPanel.onDidDispose(() => {
      stopViewerProcess();
      viewerPanel = null;
    });
    viewerPanel.webview.onDidReceiveMessage(async (msg) => {
      if (msg.type === "copy") {
        await vscode.env.clipboard.writeText(msg.text);
        vscode.window.showInformationMessage(`已复制: ${msg.text}`);
      } else if (msg.type === "insert") {
        const ed = vscode.window.visibleTextEditors.find((e) => e.document.languageId === "python");
        if (ed) {
          await ed.edit((eb) => eb.insert(ed.selection.active, msg.text));
          vscode.window.showInformationMessage("已将 LAB 阈值插入到代码中。");
        } else {
          await vscode.env.clipboard.writeText(msg.text);
          vscode.window.showInformationMessage("未找到打开的 Python 编辑器，已复制到剪贴板。");
        }
      } else if (msg.type === "reconnect") {
        startViewerStream(env);
      } else if (msg.type === "stop") {
        stopViewerProcess();
        if (viewerPanel) viewerPanel.webview.postMessage({ status: "已停止推流（串口已释放）" });
      }
    });
  }
  startViewerStream(env);
}

function startViewerStream(env) {
  stopViewerProcess();
  if (k210Terminal && k210Terminal.exitStatus === undefined) {
    // 尝试停止终端中可能正在运行的脚本，释放串口
    k210Terminal.sendText("\x03", false);
  }
  if (viewerPanel) {
    viewerPanel.webview.postMessage({ status: `正在连接 K210 (${env.port})...` });
  }
  viewerProc = cp.spawn(
    env.py,
    [env.viewer, "--port", env.port, "--stdio"],
    { windowsHide: true }
  );

  let buf = "";
  viewerProc.stdout.on("data", (chunk) => {
    buf += chunk.toString("utf8");
    let idx;
    while ((idx = buf.indexOf("\n")) !== -1) {
      const line = buf.slice(0, idx).trim();
      buf = buf.slice(idx + 1);
      if (!line) continue;
      try {
        const msg = JSON.parse(line);
        if (viewerPanel) viewerPanel.webview.postMessage(msg);
      } catch (_) {}
    }
  });

  viewerProc.stderr.on("data", (chunk) => {
    const errText = chunk.toString("utf8").trim();
    if (errText && viewerPanel) {
      viewerPanel.webview.postMessage({ status: errText });
    }
  });

  viewerProc.on("exit", () => {
    viewerProc = null;
  });
}

function getViewerHtml() {
  return `<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8" />
<style>
  * { box-sizing: border-box; }
  body { margin: 0; padding: 14px; background: var(--vscode-editor-background); color: var(--vscode-foreground); font-family: var(--vscode-font-family); }
  .header { display: flex; flex-wrap: wrap; align-items: center; gap: 8px; margin-bottom: 12px; }
  .badge { font-size: 12px; padding: 2px 8px; border-radius: 10px; background: var(--vscode-badge-background); color: var(--vscode-badge-foreground); }
  .grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(260px, 1fr)); gap: 12px; }
  .card { background: var(--vscode-editorWidget-background); border: 1px solid var(--vscode-widget-border); border-radius: 8px; padding: 12px; }
  .card h3 { margin: 0 0 8px; font-size: 13px; display: flex; justify-content: space-between; opacity: 0.9; }
  .canvas-wrap { width: 100%; aspect-ratio: 4/3; background: #111; border-radius: 6px; overflow: hidden; cursor: crosshair; }
  canvas { width: 100%; height: 100%; display: block; image-rendering: pixelated; }
  .toolbar { display: flex; gap: 6px; flex-wrap: wrap; margin-top: 8px; }
  button { background: var(--vscode-button-background); color: var(--vscode-button-foreground); border: none; border-radius: 4px; padding: 5px 10px; cursor: pointer; font-size: 12px; }
  button:hover { background: var(--vscode-button-hoverBackground); }
  button.secondary { background: var(--vscode-button-secondaryBackground); color: var(--vscode-button-secondaryForeground); }
  .sliders { display: grid; grid-template-columns: 1fr 1fr; gap: 6px 12px; margin-top: 8px; }
  .slider-row { display: flex; flex-direction: column; font-size: 12px; }
  .slider-row label { display: flex; justify-content: space-between; }
  input[type=range] { width: 100%; }
  .code-box { margin-top: 10px; background: var(--vscode-textCodeBlock-background); border: 1px solid var(--vscode-widget-border); border-radius: 6px; padding: 8px; font-family: var(--vscode-editor-font-family), monospace; font-size: 12px; display: flex; flex-wrap: wrap; justify-content: space-between; align-items: center; gap: 6px; }
  .tip { font-size: 11px; opacity: 0.75; margin-top: 8px; line-height: 1.5; }
</style>
</head>
<body>
  <div class="header">
    <strong>K210 实时视觉工作台</strong>
    <span id="status" class="badge">连接中...</span>
    <span id="fps" class="badge">FPS: --</span>
    <button id="btnReconnect" class="secondary">重新连接</button>
    <button id="btnStop" class="secondary">停止并释放串口</button>
  </div>
  <div class="grid">
    <div class="card">
      <h3><span>原图（鼠标拖拽框选自动取 LAB）</span><span id="res">160×120</span></h3>
      <div class="canvas-wrap"><canvas id="srcCanvas" width="160" height="120"></canvas></div>
      <div class="toolbar">
        <button id="btnPause">暂停画面</button>
        <button class="secondary" id="btnReset">重置阈值</button>
      </div>
      <div class="tip">在左图按住左键框选目标颜色，右侧自动更新 LAB 阈值并实时二值化预览。</div>
    </div>
    <div class="card">
      <h3><span>二值化预览（白色 = 命中）</span><span id="hitRatio">命中: 0%</span></h3>
      <div class="canvas-wrap"><canvas id="binCanvas" width="160" height="120"></canvas></div>
      <div class="sliders">
        <div class="slider-row"><label><span>L Min</span><b id="vLmin">0</b></label><input id="lMin" type="range" min="0" max="100" value="0"></div>
        <div class="slider-row"><label><span>L Max</span><b id="vLmax">45</b></label><input id="lMax" type="range" min="0" max="100" value="45"></div>
        <div class="slider-row"><label><span>A Min</span><b id="vAmin">-128</b></label><input id="aMin" type="range" min="-128" max="127" value="-128"></div>
        <div class="slider-row"><label><span>A Max</span><b id="vAmax">127</b></label><input id="aMax" type="range" min="-128" max="127" value="127"></div>
        <div class="slider-row"><label><span>B Min</span><b id="vBmin">-128</b></label><input id="bMin" type="range" min="-128" max="127" value="-128"></div>
        <div class="slider-row"><label><span>B Max</span><b id="vBmax">127</b></label><input id="bMax" type="range" min="-128" max="127" value="127"></div>
      </div>
      <div class="code-box">
        <span id="threshCode">THRESHOLD = (0, 45, -128, 127, -128, 127)</span>
        <div style="display:flex;gap:6px;">
          <button id="btnCopy">复制</button>
          <button id="btnInsert" class="secondary">插入代码</button>
        </div>
      </div>
    </div>
  </div>
<script>
const vscode = acquireVsCodeApi();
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

let paused = false, lastImageData = null, dragStart = null, dragRect = null;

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
  return [+sliders.lMin.value, +sliders.lMax.value, +sliders.aMin.value, +sliders.aMax.value, +sliders.bMin.value, +sliders.bMax.value];
}

function syncUI() {
  for (const k of Object.keys(sliders)) labels[k].textContent = sliders[k].value;
  codeEl.textContent = 'THRESHOLD = (' + getThresh().join(', ') + ')';
  renderBinary();
}
for (const k of Object.keys(sliders)) sliders[k].addEventListener('input', syncUI);

function renderBinary() {
  if (!lastImageData) return;
  const [lMin, lMax, aMin, aMax, bMin, bMax] = getThresh();
  const w = lastImageData.width, h = lastImageData.height, src = lastImageData.data;
  const out = binCtx.createImageData(w, h), dst = out.data;
  let hits = 0;
  for (let i = 0; i < src.length; i += 4) {
    const [L, A, B] = rgb2lab(src[i], src[i+1], src[i+2]);
    const ok = L >= lMin && L <= lMax && A >= aMin && A <= aMax && B >= bMin && B <= bMax;
    const v = ok ? 255 : 0;
    if (ok) hits++;
    dst[i] = dst[i+1] = dst[i+2] = v; dst[i+3] = 255;
  }
  binCtx.putImageData(out, 0, 0);
  hitEl.textContent = '命中: ' + (hits * 100 / (w * h)).toFixed(1) + '%';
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
    sliders.lMin.value = Math.max(0, lMin - 5); sliders.lMax.value = Math.min(100, lMax + 5);
    sliders.aMin.value = Math.max(-128, aMin - 8); sliders.aMax.value = Math.min(127, aMax + 8);
    sliders.bMin.value = Math.max(-128, bMin - 8); sliders.bMax.value = Math.min(127, bMax + 8);
    syncUI();
  }
  dragStart = null;
});

document.getElementById('btnPause').onclick = e => { paused = !paused; e.target.textContent = paused ? '继续画面' : '暂停画面'; };
document.getElementById('btnReset').onclick = () => {
  sliders.lMin.value = 0; sliders.lMax.value = 45;
  sliders.aMin.value = -128; sliders.aMax.value = 127;
  sliders.bMin.value = -128; sliders.bMax.value = 127;
  dragRect = null; syncUI();
};
document.getElementById('btnCopy').onclick = () => vscode.postMessage({ type: 'copy', text: codeEl.textContent });
document.getElementById('btnInsert').onclick = () => vscode.postMessage({ type: 'insert', text: codeEl.textContent });
document.getElementById('btnReconnect').onclick = () => vscode.postMessage({ type: 'reconnect' });
document.getElementById('btnStop').onclick = () => vscode.postMessage({ type: 'stop' });

const imgObj = new Image();
imgObj.onload = () => {
  if (srcCanvas.width !== imgObj.width || srcCanvas.height !== imgObj.height) {
    srcCanvas.width = binCanvas.width = imgObj.width;
    srcCanvas.height = binCanvas.height = imgObj.height;
    document.getElementById('res').textContent = imgObj.width + '×' + imgObj.height;
  }
  srcCtx.drawImage(imgObj, 0, 0);
  lastImageData = srcCtx.getImageData(0, 0, srcCanvas.width, srcCanvas.height);
  if (dragRect) {
    srcCtx.strokeStyle = '#00ff88'; srcCtx.lineWidth = 1.5;
    srcCtx.strokeRect(dragRect.x, dragRect.y, dragRect.w, dragRect.h);
  }
  renderBinary();
};

window.addEventListener('message', e => {
  const data = e.data;
  if (!data) return;
  if (data.status) statusEl.textContent = data.status;
  if (data.fps) fpsEl.textContent = 'FPS: ' + data.fps;
  if (!paused && data.jpeg_b64) {
    imgObj.src = 'data:image/jpeg;base64,' + data.jpeg_b64;
  }
});
syncUI();
</script>
</body>
</html>`;
}

// ==================== 插件入口 ====================
function activate(context) {
  const controlProvider = new ControlViewProvider();
  const filesProvider = new K210FilesProvider();

  context.subscriptions.push(
    vscode.window.registerWebviewViewProvider("k210Studio.controlView", controlProvider),
    vscode.window.registerTreeDataProvider("k210Studio.filesView", filesProvider),
    vscode.window.onDidChangeActiveTextEditor(() => controlProvider.updateState()),

    vscode.commands.registerCommand("k210Studio.runCurrent", () => {
      try {
        const file = getActivePythonFile();
        if (file) runInTerminal(["run", file]);
      } catch (e) {
        vscode.window.showErrorMessage(e.message);
      }
    }),

    vscode.commands.registerCommand("k210Studio.uploadMain", async () => {
      try {
        const file = getActivePythonFile();
        if (!file) return;
        const ok = await vscode.window.showWarningMessage(
          `确定将 ${path.basename(file)} 烧录覆盖到板载 /flash/main.py 并重启吗？`,
          { modal: true },
          "确定烧录"
        );
        if (ok === "确定烧录") {
          runInTerminal(["upload", file, "/flash/main.py", "--reset"]);
        }
      } catch (e) {
        vscode.window.showErrorMessage(e.message);
      }
    }),

    vscode.commands.registerCommand("k210Studio.openViewer", () => {
      try {
        openViewerPanel();
      } catch (e) {
        vscode.window.showErrorMessage(e.message);
      }
    }),

    vscode.commands.registerCommand("k210Studio.openRepl", () => {
      try {
        runInTerminal(["repl"]);
      } catch (e) {
        vscode.window.showErrorMessage(e.message);
      }
    }),

    vscode.commands.registerCommand("k210Studio.reset", () => {
      try {
        runInTerminal(["reset"]);
      } catch (e) {
        vscode.window.showErrorMessage(e.message);
      }
    }),

    vscode.commands.registerCommand("k210Studio.flashFirmware", async () => {
      try {
        const picked = await vscode.window.showOpenDialog({
          canSelectMany: false,
          openLabel: "选择要烧录的固件或模型",
          filters: { "K210 固件/模型": ["bin", "kfpkg", "kmodel"] },
        });
        if (!picked || !picked[0]) return;
        const filePath = picked[0].fsPath;
        const args = ["flash", filePath];
        if (filePath.toLowerCase().endsWith(".kmodel")) {
          const addr = await vscode.window.showInputBox({
            prompt: "请输入 .kmodel 烧录地址（十六进制，例如 0x300000）",
            value: "0x300000",
          });
          if (!addr) return;
          args.push("-a", addr.trim());
        }
        runInTerminal(args);
      } catch (e) {
        vscode.window.showErrorMessage(e.message);
      }
    }),

    vscode.commands.registerCommand("k210Studio.refreshFiles", () => filesProvider.refresh()),

    vscode.commands.registerCommand("k210Studio.deleteFile", async (item) => {
      if (!item || !item.remotePath) return;
      const ok = await vscode.window.showWarningMessage(
        `确定删除 K210 上的文件 ${item.remotePath} 吗？`,
        { modal: true },
        "删除"
      );
      if (ok !== "删除") return;
      try {
        await execToolCapture(["rm", item.remotePath]);
        vscode.window.showInformationMessage(`已删除 ${item.remotePath}`);
        filesProvider.refresh();
      } catch (e) {
        vscode.window.showErrorMessage(`删除失败: ${e.message}`);
      }
    })
  );
}

function deactivate() {
  stopViewerProcess();
}

module.exports = { activate, deactivate };
