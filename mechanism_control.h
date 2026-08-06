#ifndef MECHANISM_CONTROL_H_
#define MECHANISM_CONTROL_H_

#include "rcs.h"
#include "coord_tf.h"

typedef struct
{
    float gim;
    float ext;
    float lift;
} Mech_Pose;

extern PWM_Device_t gimbal_servo;
extern PWM_Device_t tray_servo;
extern Motor_Ctrl_Node ext_motor;
extern Motor_Ctrl_Node lift_motor;
extern PWM_Device_t claw_servo;
extern volatile uint8_t grab_state;
extern volatile uint8_t grab_done;

/* 三个圆环对应的绝对机构目标；Ring_Save_3只保存，不执行运动。 */
extern volatile Mech_Pose ring_tar[3];
extern volatile uint8_t ring_tar_ok;
extern float ring_lift;

/**
 * @brief 初始化三个舵机、两个RM2006角度环和CAN1编码器反馈。
 * @note 本函数不下发机构运动目标。
 */
void Mech_Init(void);

/**
 * @brief 设置云台相对转动角度。
 */
void Gimbal_Move_Rel(float delta_angle);

/**
 * @brief 设置伸缩RM2006相对转动角度，当前单位为电机转子度数。
 */
void Ext_Move_Rel(float delta_angle);

/**
 * @brief 设置升降RM2006相对转动角度，当前单位为电机转子度数。
 */
void Lift_Move_Rel(float delta_angle);

/**
 * @brief 周期更新三个舵机和两个RM2006，并统一发送CAN控制量。
 */
void Mech_Update(void);

/**
 * @brief 从当前机构位置启动一次固定角度抓取放置调试流程。
 */
void Grab_Start(void);

/**
 * @brief 使用上位机0x33相机坐标启动抓取。
 * @return 外参和机构比例有效时返回1，否则返回0且不启动。
 */
uint8_t Grab_Start_Vision(Vec3 cam);

/**
 * @brief 周期执行固定角度抓取放置调试流程。
 */
void Grab_Update(void);

/**
 * @brief 在云台保持当前观察姿态时，保存左、中、右三个圆环目标。
 * @note 输入为三个圆心的相机平面毫米偏差；本函数不移动任何机构。
 * @note 手动调用示例：
 *       Ring_Save_3(ring_scan_cam[0], ring_scan_cam[1], ring_scan_cam[2]);
 */
uint8_t Ring_Save_3(Vec3 left, Vec3 middle, Vec3 right);

#endif
