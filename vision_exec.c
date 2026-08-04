#include "vision_cmd.h"
#include "rcs.h"
#include "action_localization.h"
#include "mechanism_control.h"

float ring_kp = 1.0f;
float ring_spd = 200.0f;
float ring_err = 10.0f;

static uint8_t grab_run;
static uint8_t turn_run;
static float turn_x;
static float turn_y;
static float turn_yaw;
static float turn_spd;
static uint8_t ring_good;
static uint8_t ring_done;
static uint32_t ring_seen;
static uint32_t ring_last_us;
static uint8_t ring_stale;

static void Fail(uint8_t code, uint8_t step)
{
    cmd_err = code;
    fail_code = code;
    fail_step = step;
    fail_cnt++;
}

void VisCmd_Run(void)
{
    Vec3 base;
    int16_t angle;
    uint32_t now = RTOS_Get_RealTime_Us();
    uint8_t new_ring = ring_seen != ring_cnt;

    /* ring_id=0才控制底盘；1/2/3只留给三环坐标记录。 */
    if ((ring_id == 0U) && (ring_cnt != 0U) && (cmd_busy == 0U)) {
        if (new_ring != 0U) {
            if ((uint32_t)(ring_us - ring_last_us) > 200000U) {
                ring_good = 0U;
                ring_done = 0U;
            }
            ring_seen = ring_cnt;
            ring_last_us = ring_us;
        }

        if ((uint32_t)(now - ring_us) > 200000U) {
            if (ring_stale == 0U) {
                /* 只记录数据过期，不改变当前机构和底盘行为。 */
                Fail(CMD_STALE, 0x31U);
                ring_stale = 1U;
            }
        } else if (ring_done == 0U) {
            ring_stale = 0U;
            base = Cam_Vec_To_Base(ring_off);
            if (Action_Ring_Align(base.x, base.y,
                                  ring_kp, ring_spd, ring_err) == 0U) {
                ring_good = 0U;
            } else if (new_ring != 0U) {
                ring_good = ring_stable != 0U ? (uint8_t)(ring_good + 1U) : 0U;
                if (ring_good >= 3U) {
                    Vision_Comm_Send_Response(VISION_COMM_RESPONSE_MOVE_DONE);
                    ring_done = 1U;
                }
            }
        }
    }

    /* 0x51只重设软件零点；当前上位机协议没有定义清零完成响应。 */
    if ((cmd_new != 0U) && (cmd_code == 0x51U)) {
        if (cmd_data[0] != 0U) {
            Gyro_Clear_Z();
            action_localization_pose.yaw = 0.0f;
        }
        VisCmd_Done(0U);
    }

    /* 0x61为相对偏航角，收到时锁定当前位置和目标Yaw。 */
    if ((cmd_new != 0U) && (cmd_code == 0x61U)) {
        angle = (int16_t)((uint16_t)cmd_data[0] |
                          ((uint16_t)cmd_data[1] << 8));
        turn_spd = (float)cmd_data[2];
        if (turn_spd > 0.0f) {
            turn_x = action_localization_pose.x;
            turn_y = action_localization_pose.y;
            turn_yaw = action_localization_pose.yaw + (float)angle;
            turn_run = 1U;
            cmd_new = 0U;
        } else {
            Fail(CMD_BAD, 0x61U);
            cmd_new = 0U;
            cmd_busy = 0U;
        }
    }

    if (turn_run != 0U) {
        if (Action_Localization_P2P(turn_x, turn_y, turn_yaw,
                                    ACTION_MOVE_SPEED_DEFAULT,
                                    turn_spd) != 0U) {
            turn_run = 0U;
            VisCmd_Done(VISION_COMM_RESPONSE_ROTATE_DONE);
        }
    }

    /* 现在只自动执行视觉抓取；action=0放置留给三环流程接入。 */
    if ((cmd_new != 0U) && (cmd_code == 0x44U) && (cmd_data[0] == 1U)) {
        if (Grab_Start_Vision(obj_lock) != 0U) {
            grab_run = 1U;
            cmd_new = 0U;
        } else {
            Fail(CMD_UNCAL, 0x44U);
            cmd_new = 0U;
            cmd_busy = 0U;
        }
    }

    if (grab_run != 0U) {
        Grab_Update();
        if (grab_done != 0U) {
            grab_done = 0U;
            grab_run = 0U;
            VisCmd_Done(VISION_COMM_RESPONSE_CRANE_DONE);
        }
    }
}
