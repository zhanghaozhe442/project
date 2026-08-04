#ifndef VISION_COMM_H_
#define VISION_COMM_H_

#include <stdint.h>
#include "RCS_Pin_Mapping.h"

/* 普通帧固定为6字节载荷，二维码字符串最长60字节。 */
#define VISION_COMM_PAYLOAD_SIZE   6U
#define VISION_COMM_QR_MAX_LENGTH 60U

/* 最近一帧通过完整协议校验后的帧类型。 */
typedef enum
{
    VISION_COMM_FRAME_NONE = 0,
    VISION_COMM_FRAME_COMMAND,
    VISION_COMM_FRAME_QRCODE
} Vision_Comm_Frame_Type;

/* STM32完成任务后发送给视觉端的响应类型。 */
typedef enum
{
    VISION_COMM_RESPONSE_MOVE_DONE   = 0x39,
    VISION_COMM_RESPONSE_ROTATE_DONE = 0x40,
    VISION_COMM_RESPONSE_CRANE_DONE  = 0x43
} Vision_Comm_Response;

/*
 * 视觉接收结果，只保存协议数据，不执行对应功能码。
 * valid_frame_count在一整帧提交完成后递增，可用于判断是否收到新数据。
 */
typedef struct
{
    uint8_t last_frame_type;                       /* Vision_Comm_Frame_Type */
    uint8_t function_code;                         /* 最近有效帧的功能码 */
    uint8_t payload[VISION_COMM_PAYLOAD_SIZE];     /* 普通帧6字节原始载荷 */

    uint8_t qr_length;                             /* 二维码有效字符数 */
    char qr_text[VISION_COMM_QR_MAX_LENGTH + 1U]; /* 末尾自动补'\0' */

    uint32_t valid_frame_count;  /* 通过校验的总帧数 */
    uint32_t xor_error_count;    /* XOR校验失败总数 */
    uint32_t format_error_count; /* 功能码、长度或帧尾错误总数 */
} Vision_Comm_Rx;

extern volatile Vision_Comm_Rx vision_comm_rx;

/**
 * @brief 配置视觉串口并开始中断接收，串口参数固定为115200、8N1。
 * @param usart_map 使用的STM32串口及引脚映射。
 * @note 本函数只建立接收协议，不发送响应，也不执行任何功能码。
 */
void Vision_Comm_Init(RCS_PIN_USART usart_map);

/**
 * @brief 发送一次任务完成响应，供后续任务状态机在完成时调用。
 * @param response 移动完成、旋转完成或塔吊完成。
 * @note 该接口使用阻塞发送，不应在串口接收中断中调用。
 */
void Vision_Comm_Send_Response(Vision_Comm_Response response);

#endif
