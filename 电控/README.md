# 精简小车工程使用说明

打开 MDK-ARM/basic_car.uvprojx，使用 Keil ARM Compiler 5.06 编译，烧录 Output/basic_car.hex。

## 模式与用户按键

开机默认 BoolueTooth 模式，电机停止、舵机回中。用户按键 KEY1（PA0）单击切换 PWM 模式，再次单击停车、舵机回中并返回 BoolueTooth。长按只切换一次。
蓝牙沿用原 APP 的五个 A 接管、A～H方向、Z停止及超时停车逻辑。OLED首行仅显示Mode:Bluetooth或Mode:PWM；第二行在蓝牙名称后显示Linking....或Connected。从PWM返回蓝牙后清空接管状态。名称超过6字符时滚动显示，连接状态完整显示。
PC13 高电平强制停车；本项目不提供电池欠压自动保护。

## 参数文件

学生调参集中在 Inc/car_config.h：BLUETOOTH_DEVICE_NAME、LEFT_MOTOR_PWM、RIGHT_MOTOR_PWM、SERVO_CENTER_US、SERVO_PULSE_US。
只有舵机脉宽控制方式，已删除 SERVO_USE_PULSE 与 SERVO_ANGLE_DEG。
蓝牙默认名称已恢复到 Inc/car_config.h 的 BLUETOOTH_DEVICE_NAME，当前为 GOGO，修改后重新编译烧录。
遥控角度换算仍供蓝牙方向控制使用，不作为学生调参接口。

## OLED 六行显示

```text
Mode:Bluetooth
BT:GOGO Connected
L P:+1500 V:+0.12
R P:+1000 V:+0.08
S:1500us A:+0.0
BAT:11.92V
```

第一行模式；第二行配置名称及连接状态；第三、四行分别为左右轮实际输出PWM及编码器线速度，V单位m/s。
第五行S为舵机脉宽（微秒），A为根据脉宽与中位标定换算的指令角（度），不是实测前轮角。
第六行沿用原车PC1/ADC2_IN11、11:1分压、3.3V基准显示电池电压；未标定电量曲线，不显示百分比。
128×64屏幕使用压缩到10像素高的字体显示六行；需实车检查清晰度与电压精度。

## 串口1调参与反馈

USART1：115200、8N1、ASCII。PA9 TX接USB-TTL RX、PA10 RX接USB-TTL TX，并共地。
无需换行；连续空闲30ms后处理命令，也兼容CRLF。每次完整发送一条，等待OK/ERR回复后再发下一条。

| 参数 | 范围 | 含义 |
|---|---|---|
| LEFT_MOTOR_PWM | 整数 -6900～6900 | 左轮PWM，正前进、负后退、0停止 |
| RIGHT_MOTOR_PWM | 整数 -6900～6900 | 右轮PWM |
| SERVO_CENTER_US | 整数 800～2200 | 停车中位脉宽，微秒 |
| SERVO_PULSE_US | 整数 800～2200 | PWM模式运动脉宽，微秒 |

```text
SET LEFT_MOTOR_PWM=1500
SET SERVO_PULSE_US=1600
SET LEFT_MOTOR_PWM=1500,RIGHT_MOTOR_PWM=1500,SERVO_PULSE_US=1600
GET
```

SET可组合四项数值参数中的任意数量参数，用逗号分隔。全部校验成功后一次生效，回复OK SET；任何一项出错均不提交。
GET返回CFG和当前参数（包括只读蓝牙名称）。蓝牙名称、角度和模式选择参数均不接受SET，返回ERR UNKNOWN_PARAM。
数值调参下一控制周期生效；只在PWM模式使用给定的轮PWM和运动舵机脉宽，SET本身不会切换模式。
蓝牙名称只能修改Inc/car_config.h中的BLUETOOTH_DEVICE_NAME后重新编译烧录。上电改名时保持手机断开；OLED显示配置名，实际结果由BT启动信息报告。
参数只保存在RAM，复位恢复头文件默认值。单条命令最多383字符，重复键、超限、未知参数均报错。

周期反馈示例：Time_ms:1000,Enc_Left:12,Enc_Right:10,V_Left:0.1234m/s,V_Right:0.1028m/s,Param_Mode:0
为兼容原采集工具，Param_Mode字段保留：0=蓝牙，1=PWM。

## 验证

主机测试：verify_control.py、verify_serial.py、verify_idle_frame.py、verify_encoder_raw.py。
Keil日志：MDK-ARM/build.log。主机与编译验证不替代实车测试。

## 编码器原始连续读数

串口Enc_Left、Enc_Right现在分别是采样时刻TIM4、TIM8的原始CNT值，范围0～65535，与硬件计数器不清零连续运行的读数一致。
硬件正向65535后回绕0，反向0后回绕65535；与车轮转一圈无关。不再输出64位软件累计值。
原始右轮CNT没有软件取反，可能与左轮在车辆同向运动时计数方向相反；这就是硬件原始值。
速度仍使用两个采样值的16位回绕差分，右轮速度保持原来的软件极性修正，故线速度和OLED转速方向不变。
硬件CNT不在采样时清零；复位/重新上电后定时器从初始值开始。
单个采样间隔的实际净计数绝对值必须小于32768，才能唯一判断方向；正常5ms采样按此使用。
测一圈时若跨过回绕点，不能直接用普通终值减起值：应将差值修正到−32768～32767范围再比较。
这不是无限累计里程计，也不是双向均递增的总行程。旧实验文档的临时软件累计操作不再用于此串口字段。
测试verify_encoder_raw.py验证硬件CNT不被清零、正反回绕、连续差分与速度方向。
