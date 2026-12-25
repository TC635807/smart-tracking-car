/**
  ******************************************************************************
  * @file    bsp_camera.h
  * @brief   任务三 K210 视觉上位机通信驱动（UART4 / PC11-RX / 115200-8-N-1）
  * @note    11 字节二进制帧协议（兼容任务三官方固件 STM32_HAL_CN6_V7_9 及
  *          学生实验版_视觉巡线.py / task3_vision_nav.py）：
  *            [0] 0x7B  帧头
  *            [1] 0xA5  协议标志 CAMERA_PROTOCOL_TAG
  *            [2] mode  0=正常巡线, 1=右急转差速, 2=左急转差速
  *            [3] vxH   目标速度高位（有符号 int16，单位 mm/s，范围 -1000..+1000）
  *            [4] vxL   目标速度低位
  *            [5] 0x00  保留（必须为 0）
  *            [6] 0x00  保留（必须为 0）
  *            [7] vzH   前轮目标转角高位（有符号 int16，单位 mrad，范围 -600..+600，正左负右）
  *            [8] vzL   前轮目标转角低位
  *            [9] XOR   前 9 字节异或校验（bytes[0] ^ ... ^ bytes[8]）
  *            [10] 0x7D 帧尾
  ******************************************************************************
  */

#ifndef __BSP_CAMERA_H
#define __BSP_CAMERA_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#ifndef CAMERA_HOST_TEST
#include "main.h"
#endif

/* ============================ 协议常量 ============================ */
#define CAMERA_FRAME_LEN           11u
#define CAMERA_FRAME_HEAD          0x7Bu
#define CAMERA_PROTOCOL_TAG        0xA5u
#define CAMERA_FRAME_TAIL          0x7Du
#define CAMERA_BYTE_TIMEOUT_MS     50u
#define CAMERA_LINK_TIMEOUT_MS     1000u   /* 1秒未收到新帧自动安全停车，防止失联飞车 */
#define CAMERA_MAX_SPEED_MMPS      1000
#define CAMERA_MAX_STEER_MRAD      600
#define CAMERA_MAX_STEER_RAD       0.60f
#define CAMERA_RX_BUF_SIZE         128u

/* ============================ 类型定义 ============================ */
typedef enum
{
  CAMERA_MODE_NORMAL = 0,  /* 正常阿克曼巡线：(vx, vz) */
  CAMERA_MODE_RIGHT  = 1,  /* 右急转：前轮右打死，左轮 +vx、右轮 -vx */
  CAMERA_MODE_LEFT   = 2   /* 左急转：前轮左打死，左轮 -vx、右轮 +vx */
} Camera_Mode_t;

typedef struct
{
  uint8_t       enabled;        /* 1 = 允许摄像头接管底盘控制（默认 1） */
  uint8_t       active;         /* 1 = 当前由摄像头控制 */
  uint8_t       emergency;      /* 1 = 摄像头当前下发停车帧（vx <= 0） */
  Camera_Mode_t mode;           /* 当前模式 */
  float         vx_mps;         /* 最近一帧速度命令，m/s */
  float         vz_rad;         /* 最近一帧前轮转角命令，rad（+左 -右） */
  uint32_t      rx_bytes;       /* UART4 累计接收字节数 */
  uint32_t      rx_frames;      /* 累计解析成功的有效帧数 */
  uint32_t      rx_errors;      /* UART4 硬件错误（ORE/FE/NE/PE）次数 */
  uint32_t      bad_frames;     /* 校验/格式/范围拒绝次数 */
  uint32_t      last_frame_ms;  /* 最近一次收到有效帧的时间戳（ms） */
} Camera_Status_t;

/* ============================ 对外接口 ============================ */
/**
  * @brief  初始化摄像头通信状态机并启动 UART4 单字节中断接收
  */
void Camera_Init(void);

/**
  * @brief  周期处理函数（建议 10ms 在 StartLineFollowTask 中调用）
  * @note   从环形缓冲取出字节并解析，收到有效帧时更新底盘目标速度/转角/模式
  */
void Camera_Process(void);

/**
  * @brief  单字节协议解析入口（也可供主机单元测试直接喂字节）
  * @return 1 = 解析出一帧完整有效命令，0 = 尚未成帧或被拒
  */
uint8_t Camera_FeedByte(uint8_t byte, uint32_t now_ms);

/**
  * @brief  启用/禁用摄像头控制接管（默认启用）
  */
void Camera_SetEnabled(uint8_t enable);
uint8_t Camera_IsEnabled(void);

/**
  * @brief  手动接管（串口/蓝牙发指令时调用），释放摄像头当前占用标志
  */
void Camera_ReleaseControl(void);

/**
  * @brief  获取摄像头通信与最新命令快照
  */
void Camera_GetStatus(Camera_Status_t *out);

/**
  * @brief  获取 OLED/串口状态文本（"LINKING..." / "C4:BYTES" / "C4:STOP" / "C4:RUN"）
  */
const char *Camera_LinkText(void);

#ifndef CAMERA_HOST_TEST
void Camera_RxCallback(UART_HandleTypeDef *huart);
void Camera_ErrorCallback(UART_HandleTypeDef *huart);
#endif

#ifdef __cplusplus
}
#endif

#endif /* __BSP_CAMERA_H */
