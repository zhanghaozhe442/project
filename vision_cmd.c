#include "vision_cmd.h"
#include "rcs.h"

volatile uint8_t cmd_new;
volatile uint8_t cmd_busy;
volatile uint8_t cmd_code;
volatile uint8_t cmd_data[VISION_COMM_PAYLOAD_SIZE];
volatile uint8_t cmd_err;
volatile uint8_t fail_code;
volatile uint8_t fail_step;
volatile uint32_t fail_cnt;

volatile Vec3 obj_cam;
volatile Vec3 obj_lock;
volatile Vec3 ring_off;
volatile Vec3 ring_scan_cam[3];
volatile uint8_t ring_id;
volatile uint8_t ring_stable;
volatile uint8_t ring_scan_mask;
volatile uint8_t ring_select;
volatile uint8_t qr_new;
volatile uint32_t obj_cnt;
volatile uint32_t ring_cnt;
volatile uint32_t obj_us;
volatile uint32_t ring_us;

static uint32_t seen_cnt;
static uint8_t last_code;
static uint8_t last_data[VISION_COMM_PAYLOAD_SIZE];
static uint8_t has_last;
static uint32_t last_us;
static uint32_t dup_us = 800000U;
static uint32_t obj_max_us = 500000U;

static int16_t Get_S16(uint8_t low, uint8_t high);
static uint8_t Same_Cmd(uint8_t code, const uint8_t *data);

/**
 * @brief 从接收层取出一帧，并完成数据更新、重复判断和任务登记。
 *
 * 本函数不直接调用导航或机构动作；动作由VisCmd_Run()推进。
 */
void VisCmd_Update(void)
{
    uint8_t data[VISION_COMM_PAYLOAD_SIZE];
    uint8_t code;
    uint8_t index;
    uint32_t now;

    if (seen_cnt == vision_comm_rx.valid_frame_count) {
        return;
    }
    seen_cnt = vision_comm_rx.valid_frame_count;
    now = RTOS_Get_RealTime_Us();

    if (vision_comm_rx.last_frame_type == VISION_COMM_FRAME_QRCODE) {
        qr_new = 1U;
        cmd_err = CMD_OK;
        return;
    }
    if (vision_comm_rx.last_frame_type != VISION_COMM_FRAME_COMMAND) {
        return;
    }

    code = vision_comm_rx.function_code;
    for (index = 0U; index < VISION_COMM_PAYLOAD_SIZE; index++) {
        data[index] = vision_comm_rx.payload[index];
    }

    /* 连续数据每帧都更新，相同数值也不能当成重复命令丢弃。 */
    if (code == 0x31U) {
        if (data[4] > 3U) {
            cmd_err = CMD_BAD;
            fail_code = CMD_BAD;
            fail_step = 0x31U;
            fail_cnt++;
            return;
        }
        ring_off.x = (float)Get_S16(data[0], data[1]);
        ring_off.y = (float)Get_S16(data[2], data[3]);
        ring_off.z = 0.0f;
        ring_id = data[4];
        ring_stable = data[5];
        ring_us = now;
        ring_cnt++;

        /* 三环帧只保存原始相机数据，Ring_Save_3由上层在合适时机调用。 */
        if ((ring_id >= 1U) && (ring_id <= 3U)) {
            ring_scan_cam[ring_id - 1U].x = ring_off.x;
            ring_scan_cam[ring_id - 1U].y = ring_off.y;
            ring_scan_cam[ring_id - 1U].z = 0.0f;
            if (ring_stable != 0U) {
                ring_scan_mask |= (uint8_t)(1U << (ring_id - 1U));
            } else {
                ring_scan_mask &= (uint8_t)~(1U << (ring_id - 1U));
            }
        }
        cmd_err = CMD_OK;
        return;
    }
    if (code == 0x33U) {
        obj_cam.x = (float)Get_S16(data[0], data[1]);
        obj_cam.y = (float)Get_S16(data[2], data[3]);
        obj_cam.z = (float)Get_S16(data[4], data[5]);
        obj_us = now;
        obj_cnt++;
        cmd_err = CMD_OK;
        return;
    }

    /* 只接受当前视觉协议中定义的一次性命令。 */
    switch (code) {
    case 0x21U:
    case 0x22U:
    case 0x32U:
    case 0x41U:
    case 0x42U:
    case 0x44U:
    case 0x51U:
    case 0x61U:
    case 0x71U:
        break;
    default:
        cmd_err = CMD_BAD;
        return;
    }

    /* 同一批连发在最后一帧后的800ms内只接受一次。 */
    if ((Same_Cmd(code, data) != 0U) && ((uint32_t)(now - last_us) < dup_us)) {
        last_us = now;
        return;
    }

    if (cmd_busy != 0U) {
        if (Same_Cmd(code, data) == 0U) {
            cmd_err = CMD_BUSY;
        } else {
            last_us = now;
        }
        return;
    }

    /* 抓取命令锁定到来前最近的一帧有效物料坐标。 */
    if (code == 0x44U) {
        if (data[0] > 1U) {
            cmd_err = CMD_BAD;
            return;
        }
        if (data[0] == 1U) {
            if ((obj_cnt == 0U) || ((uint32_t)(now - obj_us) > obj_max_us)) {
                cmd_err = CMD_STALE;
                return;
            }
            obj_lock.x = obj_cam.x;
            obj_lock.y = obj_cam.y;
            obj_lock.z = obj_cam.z;
        }
    }

    if ((code == 0x42U) &&
        ((data[0] < 1U) || (data[0] > 3U))) {
        cmd_err = CMD_BAD;
        fail_code = CMD_BAD;
        fail_step = code;
        fail_cnt++;
        return;
    }
    if (code == 0x42U) {
        ring_select = data[0];
    }

    cmd_code = code;
    for (index = 0U; index < VISION_COMM_PAYLOAD_SIZE; index++) {
        cmd_data[index] = data[index];
        last_data[index] = data[index];
    }
    last_code = code;
    last_us = now;
    has_last = 1U;
    cmd_new = 1U;
    cmd_busy = 1U;
    cmd_err = CMD_OK;
}

void VisCmd_Done(uint8_t response)
{
    if (cmd_busy == 0U) {
        return;
    }
    if (response != 0U) {
        Vision_Comm_Send_Response((Vision_Comm_Response)response);
    }
    cmd_new = 0U;
    cmd_busy = 0U;
    cmd_err = CMD_OK;
}

static int16_t Get_S16(uint8_t low, uint8_t high)
{
    /* 上位机使用小端序发送有符号16位坐标。 */
    return (int16_t)((uint16_t)low | ((uint16_t)high << 8));
}

static uint8_t Same_Cmd(uint8_t code, const uint8_t *data)
{
    uint8_t index;

    /* 功能码和全部6字节载荷都相同，才属于同一个一次性命令。 */
    if ((has_last == 0U) || (code != last_code)) {
        return 0U;
    }
    for (index = 0U; index < VISION_COMM_PAYLOAD_SIZE; index++) {
        if (data[index] != last_data[index]) {
            return 0U;
        }
    }
    return 1U;
}
