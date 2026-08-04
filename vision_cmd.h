#ifndef VISION_CMD_H_
#define VISION_CMD_H_

#include <stdint.h>
#include "coord_tf.h"
#include "vision_comm.h"

/*
 * 调用顺序：
 *
 * 1. 系统初始化时先调用Vision_Comm_Init()配置视觉串口。
 * 2. 周期调用Action_Localization_Update()更新Action位置和陀螺仪Yaw。
 * 3. 调用VisCmd_Update()读取最新接收帧。
 * 4. 紧接着调用VisCmd_Run()推进偏航校正、圆环精定位和视觉抓取。
 * 5. 动作运行期间保持cmd_busy为1，重复命令会被忽略。
 * 6. 任务真正完成后由VisCmd_Run()调用VisCmd_Done()发送响应。
 *
 * 示例：
 *
 * Action_Localization_Update();
 * VisCmd_Update();
 * VisCmd_Run();
 *
 * 0x31载荷：[offset_x][offset_y][ring_id][stable]。
 * ring_id=0用于底盘精定位，ring_id=1/2/3只保存三环原始坐标。
 * 0x33直接更新obj_cam、obj_cnt和obj_us；0x44抓取时锁定obj_lock。
 */
enum
{
    CMD_OK = 0,
    CMD_BUSY,
    CMD_BAD,
    CMD_STALE,
    CMD_UNCAL
};

/* 未自动执行的命令仍由后续任务读取cmd_code/cmd_data并清除cmd_new。 */
extern volatile uint8_t cmd_new;
extern volatile uint8_t cmd_busy;
extern volatile uint8_t cmd_code;
extern volatile uint8_t cmd_data[VISION_COMM_PAYLOAD_SIZE];
extern volatile uint8_t cmd_err;
extern volatile uint8_t fail_code;
extern volatile uint8_t fail_step;
extern volatile uint32_t fail_cnt;

/* 连续视觉数据及其接收时间，时间单位为微秒。 */
extern volatile Vec3 obj_cam;
extern volatile Vec3 obj_lock;
extern volatile Vec3 ring_off;
extern volatile Vec3 ring_scan_cam[3];
extern volatile uint8_t ring_id;
extern volatile uint8_t ring_stable;
extern volatile uint8_t ring_scan_mask;
extern volatile uint8_t ring_select;
extern volatile uint8_t qr_new;
extern volatile uint32_t obj_cnt;
extern volatile uint32_t ring_cnt;
extern volatile uint32_t obj_us;
extern volatile uint32_t ring_us;

/* 圆环精定位参数，可在Keil Watch中调整。 */
extern float ring_kp;
extern float ring_spd;
extern float ring_err;

/**
 * @brief 周期处理vision_comm收到的最新一帧。
 * @note 建议与底盘或机构控制任务同周期调用，不能放在串口中断中。
 */
void VisCmd_Update(void);

/**
 * @brief 消费已解析数据，推进偏航校正、圆环精定位或视觉抓取。
 * @note 与VisCmd_Update()在同一个固定周期任务中调用。
 */
void VisCmd_Run(void);

/**
 * @brief 结束当前一次性命令并解除忙碌。
 * @param response 填完成响应类型；填0只解除忙碌，不发送响应。
 * @note 只能在实际动作结束后调用，不能在刚收到命令时调用。
 */
void VisCmd_Done(uint8_t response);

#endif
