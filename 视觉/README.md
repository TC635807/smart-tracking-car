# K210 视觉模块 VS Code 开发环境

本项目面向 **亚博智能（Yahboom）CanMV K210** 视觉模块（MicroPython 2.1.1），支持在 VS Code 中进行代码补全、一键在内存中运行调试、上传开机自启脚本、串口交互终端以及固件/模型烧录。

## 目录结构

- `src/main.py`：持续运行的摄像头 + LCD 实时预览示例
- `src/hello_k210.py`：30 帧快速自检脚本（不修改板载 `/flash/main.py`）
- `tools/k210_tool.py`：K210 串口工具（自动识别 CH340 串口，支持运行、上传、查看文件、重启、终端、烧录）
- `stubs/`：CanMV / MaixPy 类型提示存根（为 `sensor`、`image`、`lcd`、`KPU`、`Maix`、`machine`、`utime` 等提供智能补全）
- `.vscode/`：VS Code 解释器、Pylance 存根路径及一键任务配置

## 在 VS Code 中快速使用

1. 用 VS Code 打开目录：`D:\智能循迹小车\视觉`
2. 打开任意代码文件（如 `src/main.py`）：
   - **一键运行当前脚本（推荐调试用）**：按 **`Ctrl + Shift + B`**
     - 直接将当前脚本发送到 K210 内存中运行，**不会覆盖 `/flash/main.py`**，终端实时打印输出，按 `Ctrl + C` 即可停止。
   - **其他一键任务**：按 `Ctrl + Shift + P` -> 输入并选择 `Tasks: Run Task`：
     - `K210: 运行当前脚本 (Run)`
     - `K210: 上传当前脚本为开机自启 (/flash/main.py)`
     - `K210: 上传当前脚本到 SD 卡 (/sd/main.py)`
     - `K210: 检测连接与设备信息 (Info)`
     - `K210: 查看板载与 SD 卡文件 (ls)`
     - `K210: 打开串口交互终端 (REPL)`（按 `Ctrl + ]` 退出）
     - `K210: 软重启设备 (Reset)`

## 命令行常用指令

```powershell
# 查看当前串口与设备信息
.\.venv\Scripts\python.exe .\tools\k210_tool.py info

# 在内存中运行脚本（自动探测 CH340 串口，也可加 -p COM7 指定）
.\.venv\Scripts\python.exe .\tools\k210_tool.py run .\src\main.py

# 上传为开机自启并自动重启
.\.venv\Scripts\python.exe .\tools\k210_tool.py upload .\src\main.py /flash/main.py --reset

# 查看板载文件
.\.venv\Scripts\python.exe .\tools\k210_tool.py ls

# 烧录固件 (.bin/.kfpkg) 或模型 (.kmodel)
.\.venv\Scripts\python.exe .\tools\k210_tool.py flash .\firmware.bin
.\.venv\Scripts\python.exe .\tools\k210_tool.py flash .\model.kmodel -a 0x300000
```

## 提示

- **串口占用**：运行任务或打开 REPL 时，请确保 VS Code 的 Serial Monitor、串口助手或 CanMV IDE 未占用同一个 COM 口。
- **实时画面预览**：通过 `lcd.display(img)` 可直接在 K210 板载 LCD 上查看画面；如偶尔需要在电脑大屏抓取颜色阈值（LAB 阈值编辑器），可配合官方 CanMV IDE 使用，写代码和调试仍全部在 VS Code 完成。
