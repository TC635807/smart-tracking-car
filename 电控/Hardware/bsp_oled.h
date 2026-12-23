#ifndef BSP_OLED_H
#define BSP_OLED_H
#include <stdint.h>
#include <stddef.h>
/* 原车128x64 OLED，6x9显示单元：每行21字符，7行共63像素。 */
#define OLED_LINE_HEIGHT 9u
#define OLED_ROW_COUNT 7u
typedef struct {
 char bluetooth_name[19];
 uint8_t connected;
 uint8_t cam_active;            /* 1 = K210 摄像头控制已激活 */
 uint8_t cam_emergency;         /* 1 = 摄像头当前下发停车帧 (vx<=0) */
 uint8_t cam_mode;              /* 0=正常(N), 1=右急转(R), 2=左急转(L) */
 uint32_t cam_rx_bytes;         /* UART4 累计接收字节数 */
 uint32_t cam_rx_frames;        /* UART4 累计有效帧数 */
 float cmd_vx;                  /* 当前目标线速度，m/s */
 float cmd_vz;                  /* 当前目标前轮转角，rad */
 float duty[2];                 /* 实际下发的带方向占空比，% */
 float speed[2];                /* 编码器滤波速度，m/s */
 uint16_t servo_us;
 float servo_deg;               /* 由脉宽反算的指令角度，不是传感器实测角度 */
 uint8_t incremental;          /* 双轮统一PID模式 */
 float gains[2][3];             /* 当前运行中的Kp/Ki/Kd，含蓝牙调参结果 */
} OLED_Status;
void OLED_Init(void);
void OLED_Poll(void);
void OLED_Update(const OLED_Status *status);
void OLED_FormatLine(const OLED_Status *status, unsigned row, unsigned wheel,
                     char *text, size_t size);
#endif
