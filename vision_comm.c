#include "vision_comm.h"
#include "rcs.h"

/*
 * 普通帧：[0x39][功能码][6字节载荷][XOR][0xFF]
 * 二维码：[0x3A][0x81][长度N][N字节ASCII][XOR][0xFF]
 * XOR范围不包含帧头、XOR字节本身和帧尾。
 */
#define VISION_COMM_BAUD              115200U
#define VISION_COMM_COMMAND_HEAD      0x39U
#define VISION_COMM_QR_HEAD           0x3AU
#define VISION_COMM_QR_FUNCTION       0x81U
#define VISION_COMM_FRAME_TAIL        0xFFU
#define VISION_COMM_COMMAND_BODY_SIZE 9U
#define VISION_COMM_RESPONSE_SIZE     4U

/* 逐字节接收状态，普通帧定长，二维码帧根据长度字段变长。 */
typedef enum
{
    VISION_COMM_WAIT_HEAD = 0,
    VISION_COMM_READ_COMMAND,
    VISION_COMM_READ_QR_FUNCTION,
    VISION_COMM_READ_QR_LENGTH,
    VISION_COMM_READ_QR_DATA,
    VISION_COMM_READ_QR_XOR,
    VISION_COMM_READ_QR_TAIL
} Vision_Comm_Parse_State;

/* 可直接加入Keil Watch观察，只有完整帧校验成功后才更新有效数据。 */
volatile Vision_Comm_Rx vision_comm_rx;

/* 以下变量仅由视觉串口接收中断使用。 */
static RCS_PIN_USART vision_comm_usart;
static uint8_t vision_comm_state;
static uint8_t vision_comm_index;
static uint8_t vision_comm_qr_length;
static uint8_t vision_comm_qr_xor;
static uint8_t vision_comm_received_xor;
static uint8_t vision_comm_command_buffer[VISION_COMM_COMMAND_BODY_SIZE];
static uint8_t vision_comm_qr_buffer[VISION_COMM_QR_MAX_LENGTH];

static void Vision_Comm_IRQHandler(void);
static void Vision_Comm_Receive_Byte(uint8_t data);
static void Vision_Comm_Resync(uint8_t data);

/**
 * @brief 初始化接收结果、解析状态和视觉串口。
 */
void Vision_Comm_Init(RCS_PIN_USART usart_map)
{
    vision_comm_rx = (Vision_Comm_Rx){0};
    vision_comm_usart = usart_map;
    Vision_Comm_Resync(0U);

    RCS_USART_Config(usart_map.USARTx,
                     usart_map.GPIOx,
                     usart_map.GPIO_Pin_Tx,
                     usart_map.GPIO_Pin_Rx,
                     Vision_Comm_IRQHandler,
                     VISION_COMM_BAUD,
                     VISION_PRI);
}

/**
 * @brief 按视觉端定义发送固定4字节任务完成响应。
 */
void Vision_Comm_Send_Response(Vision_Comm_Response response)
{
    uint8_t frame[VISION_COMM_RESPONSE_SIZE];

    if ((response != VISION_COMM_RESPONSE_MOVE_DONE) &&
        (response != VISION_COMM_RESPONSE_ROTATE_DONE) &&
        (response != VISION_COMM_RESPONSE_CRANE_DONE)) {
        return;
    }

    frame[0] = (uint8_t)response;
    frame[1] = VISION_COMM_FRAME_TAIL;
    frame[2] = VISION_COMM_FRAME_TAIL;
    frame[3] = (uint8_t)response;
    RCS_USART_Send_Data(vision_comm_usart.USARTx, frame, VISION_COMM_RESPONSE_SIZE);
}

/**
 * @brief 视觉串口RXNE中断入口，每次读取并解析一个字节。
 */
static void Vision_Comm_IRQHandler(void)
{
    uint8_t data;

    if (USART_GetITStatus(vision_comm_usart.USARTx, USART_IT_RXNE) == SET) {
        data = (uint8_t)RCS_USART_Accept_Char(vision_comm_usart.USARTx);
        Vision_Comm_Receive_Byte(data);
        USART_ClearITPendingBit(vision_comm_usart.USARTx, USART_IT_RXNE);
    }
}

/**
 * @brief 视觉协议逐字节状态机。
 * @param data 当前串口收到的一个字节。
 */
static void Vision_Comm_Receive_Byte(uint8_t data)
{
    uint8_t index;
    uint8_t checksum = 0U;

    switch (vision_comm_state) {
    case VISION_COMM_WAIT_HEAD:
        /* 忽略噪声，直到出现普通帧头或二维码帧头。 */
        Vision_Comm_Resync(data);
        break;

    case VISION_COMM_READ_COMMAND:
        /* 帧头之后固定接收：功能码、6字节载荷、XOR和帧尾。 */
        vision_comm_command_buffer[vision_comm_index++] = data;
        if (vision_comm_index < VISION_COMM_COMMAND_BODY_SIZE) {
            break;
        }

        if (vision_comm_command_buffer[8] != VISION_COMM_FRAME_TAIL) {
            vision_comm_rx.format_error_count++;
        } else {
            for (index = 0U; index < 7U; index++) {
                checksum ^= vision_comm_command_buffer[index];
            }

            if (checksum != vision_comm_command_buffer[7]) {
                vision_comm_rx.xor_error_count++;
            } else {
                /* 先提交帧内容，最后递增计数，避免任务读到半帧数据。 */
                vision_comm_rx.function_code = vision_comm_command_buffer[0];
                for (index = 0U; index < VISION_COMM_PAYLOAD_SIZE; index++) {
                    vision_comm_rx.payload[index] = vision_comm_command_buffer[index + 1U];
                }
                vision_comm_rx.last_frame_type = VISION_COMM_FRAME_COMMAND;
                vision_comm_rx.valid_frame_count++;
            }
        }
        Vision_Comm_Resync(data);
        break;

    case VISION_COMM_READ_QR_FUNCTION:
        /* 二维码帧只接受project-main定义的0x81功能码。 */
        if (data != VISION_COMM_QR_FUNCTION) {
            vision_comm_rx.format_error_count++;
            Vision_Comm_Resync(data);
        } else {
            vision_comm_qr_xor = data;
            vision_comm_state = VISION_COMM_READ_QR_LENGTH;
        }
        break;

    case VISION_COMM_READ_QR_LENGTH:
        /* 长度只描述ASCII数据区，不包含XOR和帧尾。 */
        if (data > VISION_COMM_QR_MAX_LENGTH) {
            vision_comm_rx.format_error_count++;
            Vision_Comm_Resync(data);
        } else {
            vision_comm_qr_length = data;
            vision_comm_qr_xor ^= data;
            vision_comm_index = 0U;
            vision_comm_state = (data == 0U) ?
                                VISION_COMM_READ_QR_XOR :
                                VISION_COMM_READ_QR_DATA;
        }
        break;

    case VISION_COMM_READ_QR_DATA:
        /* 接收二维码原始ASCII，并同步累计XOR。 */
        vision_comm_qr_buffer[vision_comm_index++] = data;
        vision_comm_qr_xor ^= data;
        if (vision_comm_index >= vision_comm_qr_length) {
            vision_comm_state = VISION_COMM_READ_QR_XOR;
        }
        break;

    case VISION_COMM_READ_QR_XOR:
        vision_comm_received_xor = data;
        vision_comm_state = VISION_COMM_READ_QR_TAIL;
        break;

    case VISION_COMM_READ_QR_TAIL:
        if (data != VISION_COMM_FRAME_TAIL) {
            vision_comm_rx.format_error_count++;
        } else if (vision_comm_received_xor != vision_comm_qr_xor) {
            vision_comm_rx.xor_error_count++;
        } else {
            /* 校验成功后复制到公开缓冲区，并补字符串结束符。 */
            for (index = 0U; index < vision_comm_qr_length; index++) {
                vision_comm_rx.qr_text[index] = (char)vision_comm_qr_buffer[index];
            }
            vision_comm_rx.qr_text[vision_comm_qr_length] = '\0';
            vision_comm_rx.qr_length = vision_comm_qr_length;
            vision_comm_rx.function_code = VISION_COMM_QR_FUNCTION;
            vision_comm_rx.last_frame_type = VISION_COMM_FRAME_QRCODE;
            vision_comm_rx.valid_frame_count++;
        }
        Vision_Comm_Resync(data);
        break;

    default:
        vision_comm_rx.format_error_count++;
        Vision_Comm_Resync(data);
        break;
    }
}

/**
 * @brief 清空当前半帧；若当前字节恰好是帧头，则直接开始下一帧。
 */
static void Vision_Comm_Resync(uint8_t data)
{
    vision_comm_index = 0U;
    vision_comm_qr_length = 0U;
    vision_comm_qr_xor = 0U;
    vision_comm_received_xor = 0U;

    if (data == VISION_COMM_COMMAND_HEAD) {
        vision_comm_state = VISION_COMM_READ_COMMAND;
    } else if (data == VISION_COMM_QR_HEAD) {
        vision_comm_state = VISION_COMM_READ_QR_FUNCTION;
    } else {
        vision_comm_state = VISION_COMM_WAIT_HEAD;
    }
}
