/*
 * DEPRECATED: 本模块是 RM2026 历史视觉协议，仅保留给兼容 demo 使用。
 *
 * 正式固件 (app.elf) 使用 components/devices/vision/ 下的新协议栈
 * (vision_protocol.h / vision_link.h)，请勿引用本头文件。
 *
 * 新旧协议的关键差异：
 * - 目标 ID 映射不同（旧：OUTPOST=6/SENTRY=7/BASE=8，新：OUTPOST=0/SENTRY=6/BASE=7）
 * - 旧 BASE=8 在 3 bit 字段中无法表达
 * - 帧格式、校验、状态机完全不同
 * - 两套协议不得同时初始化同一 UART
 *
 * 统一引用：components/devices/vision/vision_protocol.h 的 RmVisionTargetId 枚举。
 */
#ifndef MASTER_PROCESS_H
#define MASTER_PROCESS_H

#include "bsp_usart.h"
#include "serial_frame_protocol.h"


#define VISION_USE_UART // 使用串口发送视觉数据


#define VISION_RECV_SIZE 18u // 当前为固定值,36字节
#define VISION_SEND_SIZE 36u



#pragma pack(1)
typedef enum
{
	NO_DELIVER = 0,
	AUTO_DELIVER = 1,
	AUTO_ALIGN = 2
} Deliver_Mode_e;

typedef enum
{
	NO_TARGET = 0,
	TARGET_CONVERGING = 1,
	READY_TO_DELIVER = 2
} Target_State_e;

typedef enum
{
	NO_TARGET_NUM = 0,
	HERO1 = 1,
	ENGINEER2 = 2,
	INFANTRY3 = 3,
	INFANTRY4 = 4,
	INFANTRY5 = 5,
	OUTPOST = 6,
	SENTRY = 7,
	BASE = 8
} Target_Type_e;

typedef struct
{
	Deliver_Mode_e deliver_mode;
	Target_State_e target_state;
	Target_Type_e target_type;

	float pitch;
	float yaw;
} Vision_Recv_s;

typedef enum
{
	COLOR_NONE = 0,
	COLOR_BLUE = 1,
	COLOR_RED = 2,
} Rival_Color_e;

typedef enum
{
	VISION_MODE_ALIGN = 0,
	VISION_MODE_SMALL_BUFF = 1,
	VISION_MODE_BIG_BUFF = 2
} Work_Mode_e;

typedef enum
{
	PELLET_SPEED_NONE = 0,
	BIG_AMU_10 = 10,
	SMALL_AMU_15 = 15,
	BIG_AMU_16 = 16,
	SMALL_AMU_18 = 18,
	SMALL_AMU_30 = 30,
} Pellet_Speed_e;

typedef struct
{
	Rival_Color_e rival_color;
	Work_Mode_e work_mode;
	Pellet_Speed_e pellet_speed;

	float yaw;
	float pitch;
	float roll;
} Vision_Send_s;
#pragma pack()

/**
 * @brief 调用此函数初始化和视觉的串口通信
 *
 * @param handle 用于和视觉通信的串口handle(C板上一般为USART1,丝印为USART2,4pin)
 */
Vision_Recv_s *VisionInit(UART_HandleTypeDef *_handle);

/**
 * @brief 发送视觉数据
 *
 */
void VisionSend();

/**
 * @brief 设置视觉发送标志位
 *
 * @param rival_color
 * @param work_mode
 * @param pellet_speed
 */
void VisionSetFlag(Rival_Color_e rival_color, Work_Mode_e work_mode, Pellet_Speed_e pellet_speed);

/**
 * @brief 设置发送数据的姿态部分
 *
 * @param yaw
 * @param pitch
 */
void VisionSetAltitude(float yaw, float pitch, float roll);

#endif // !MASTER_PROCESS_H