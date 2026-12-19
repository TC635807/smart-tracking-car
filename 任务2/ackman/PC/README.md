# Ackermann 蓝牙上位机：运行与分发

## 接收 Windows 程序包的人

解压 `AckermannControl-windows-x64.zip`，进入 `AckermannControl` 文件夹，双击 `AckermannControl.exe`。无需安装 Python 或 pip 包。必须保留同目录的 `_internal` 文件夹，不要单独复制 EXE，也不要在压缩包内直接运行。

程序包面向 Windows 10/11 x64，在 Windows x64 / Python 3.12 环境构建。其他系统请使用源码。实际蓝牙通信仍需在目标机器验证。

## 接收源码包的人

1. 安装 Python 3.11 或 3.12，包含 pip、venv 和 Tcl/Tk（官方 Windows 安装器通常默认提供）。
2. 完整解压源码包，双击 `run.bat`。脚本会在当前目录建立独立 `.venv`，安装依赖后启动。
3. 源码包自带 `wheels/pyserial-3.5-py2.py3-none-any.whl` 时，可离线安装运行；没有该目录则首次需要联网。

也可以手动运行：

```bat
python -m venv .venv
.venv\Scripts\python.exe -m pip install -r requirements.txt
.venv\Scripts\python.exe bt_control.py
```

离线安装命令：

```bat
.venv\Scripts\python.exe -m pip install --no-index --find-links wheels -r requirements.txt
```

## 实际依赖

- 第三方运行包：`pyserial==3.5`，提供 `serial` 和串口枚举功能。不要安装名为 `serial` 的其他包。
- Python 自带：`tkinter`（界面和曲线）、`math`、`queue`、`threading`、`collections`，无需写入 requirements.txt。
- Tkinter 不能通过 `pip install tkinter` 补齐。Windows 请通过 Python 安装器添加 Tcl/Tk；Linux 通常需系统安装 python3-tk。
- `PyInstaller` 仅用于制作 Windows 程序，不是源码运行依赖。

不建议直接复制已有 Python/Conda 环境文件夹给别人，解释器路径和系统依赖可能不同。

## 连接小车

先在 Windows 蓝牙设置中配对小车当前保存的蓝牙名称；当前固件上电不会自动改名。Bluetooth 模式使用串口协议，需要系统提供的蓝牙 SPP 传出虚拟 COM 口，不直接连接 BLE 服务。只有 BLE、没有虚拟 COM 口的设备无法通过这个程序直接连接。

启动后点“刷新”，选择对应 COM 口和连接方式：Bluetooth 为蓝牙 SPP（9600）；USB 为 USART1 调试口（115200）。两种模式的命令前缀由程序自动处理。串口被其他工具占用时先关闭占用程序。USB 串口连接还需对应硬件驱动。

## 重新制作 Windows 程序

在 Windows x64 上安装带 Tcl/Tk 的 Python 3.12，双击 `build_windows.bat`，需联网下载打包工具。结果位于 `dist/AckermannControl/`。将整个文件夹压缩后分发；`requirements-build.txt` 固定本次使用的 PyInstaller 版本，`build-environment.txt` 记录本次完整打包依赖。

新版分发包还附有 `firmware/ackman.hex`，需要烧录这份配套固件才能使用在线调参。

## 在线 PID 调参

请同时更新下位机固件和本次上位机。连接后自动发送 Q 和 K 查询状态与增益。右侧 PID 区分别输入左右轮 Kp、Ki、Kd，点击“应用左轮/右轮”。只有收到固件 `[PIDCFG L/R]` 回读后，状态才显示已确认；“读取当前参数”可再次核对。

参数允许 0~1000 的有限非负数，单位约定仍为 10 ms 周期下的离散系数。修改时清除该轮旧积分与输出历史，现有积分限幅、50% 总输出限幅和算法模式保持不变。只写 RAM，断电/复位恢复 task2.h 的默认值。

蓝牙命令示例（末尾需回车换行）：

```text
!K                       读取左右轮增益
!K L 1.2 0.01 0          修改左轮
!K R 1.0 0.02 0.01       修改右轮
!K B 1.1 0.01 0          同时修改两轮
```

USB 模式的命令不带 !。这些是协议示例，不代表已整定的实车参数。

## 选择位置式/增量式 PID

PID模式由左右轮共享，界面只保留一个“统一PID模式”下拉框。选择position或incremental后点击“应用双轮模式”，固件同时更新两轮；禁止单轮设置。Kp/Ki/Kd仍可分别调节。

蓝牙命令为 `!M position`、`!M incremental`；`!M`查询统一模式，`!K`读取模式和两轮增益。USB模式去掉感叹号。旧的带L/R/B轮号的M命令会报错，不会单独切换某轮。回读格式为 `[PIDMODE] position` 或 `[PIDMODE] incremental`。

实际切换模式会同时清除两轮PID历史，保留增益、限幅及目标速度；重复应用相同模式不会清空积分。模式仅RAM生效，重启恢复task2.h的统一TASK2_PID_INCREMENTAL默认值。

OLED第六行固定显示统一模式，第七行轮换左右轮Kp/Ki/Kd，七行共63像素。

## 键盘遥控

连接后自动将焦点交给遥控；也可点击“键盘接管”。支持大小写 WASD 和方向键，W/上前进、S/下后退、A/左左转、D/右右转，可组合；全部松开停车，空格急停。输入框中编辑参数时不发送运动指令，编辑结束后再点击“键盘接管”。切入输入框或切出程序窗口会清除按键并发送停车；主动断开也会发送停车。

键盘使用 J 速度命令，不需要单字节遥控解锁。蓝牙方向按钮仍兼容手机例程的单字节协议，首次先按住前进约 0.3 秒解锁；USB 方向按钮会自动转换为 J 命令。

键盘测试通过真实 Tk 事件和模拟串口验证；蓝牙实车调参、掉线等行为需在目标设备复验。主动断开/失焦停车不能替代固件心跳超时保护。
