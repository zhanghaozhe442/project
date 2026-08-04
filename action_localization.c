#include "action_localization.h"
#include "rcs.h"

volatile Action_Pose action_localization_pose;

static float Action_Localization_Limit_Angle(float angle);

//@name: Action_Localization_Init
//@brief: 初始化Action串口并清空当前位姿
void Action_Localization_Init(void)
{
    GPS_Action_Init(USART6_MAP);
    action_localization_pose = (Action_Pose){0};
}

//@name: Action_Localization_Update
//@brief: 直接记录Action X/Y和外部陀螺仪Yaw
void Action_Localization_Update(void)
{
    action_localization_pose.x   = Get_GPS_Action_X();
    action_localization_pose.y   = Get_GPS_Action_Y();
    action_localization_pose.yaw = Get_Gyro_Z();
}

//@name: Action_Localization_P2P
//@brief: 根据当前Action位置和外部陀螺仪角度移动到目标位姿
//@return: 到达返回1，移动中或输入无效返回0
uint8_t Action_Localization_P2P(float target_x,
                                float target_y,
                                float target_yaw,
                                float move_speed_max,
                                float rotate_speed_max)
{
    float error_x;
    float error_y;
    float error_yaw;
    float field_speed_x = 0.0f;
    float field_speed_y = 0.0f;
    float rotate_speed  = 0.0f;
    float move_speed;
    float robot_yaw;

    if ((!isfinite(target_x)) || (!isfinite(target_y)) || (!isfinite(target_yaw)) ||
        (!isfinite(move_speed_max)) || (!isfinite(rotate_speed_max)) ||
        (move_speed_max <= 0.0f) || (rotate_speed_max <= 0.0f) ||
        (!isfinite(action_localization_pose.x)) || (!isfinite(action_localization_pose.y)) ||
        (!isfinite(action_localization_pose.yaw))) {
        BaseMove_P2P(0.0f, 0.0f, 0.0f);
        return 0;
    }

    error_x   = target_x - action_localization_pose.x;
    error_y   = target_y - action_localization_pose.y;
    error_yaw = Action_Localization_Limit_Angle(target_yaw - action_localization_pose.yaw);

    if ((fabsf(error_x) <= ACTION_POSITION_ERR_MM) &&
        (fabsf(error_y) <= ACTION_POSITION_ERR_MM) &&
        (fabsf(error_yaw) <= ACTION_YAW_ERR_DEG)) {
        BaseMove_P2P(0.0f, 0.0f, 0.0f);
        return 1;
    }

    if (fabsf(error_x) > ACTION_POSITION_ERR_MM) {
        field_speed_x = ACTION_MOVE_KP * error_x;
    }
    if (fabsf(error_y) > ACTION_POSITION_ERR_MM) {
        field_speed_y = ACTION_MOVE_KP * error_y;
    }

    move_speed = sqrtf(field_speed_x * field_speed_x + field_speed_y * field_speed_y);
    if (move_speed > move_speed_max) {
        field_speed_x = field_speed_x * move_speed_max / move_speed;
        field_speed_y = field_speed_y * move_speed_max / move_speed;
    }

    if (fabsf(error_yaw) > ACTION_YAW_ERR_DEG) {
        rotate_speed = ACTION_YAW_KP * error_yaw;
        if (rotate_speed > rotate_speed_max) {
            rotate_speed = rotate_speed_max;
        } else if (rotate_speed < -rotate_speed_max) {
            rotate_speed = -rotate_speed_max;
        }
    }

    robot_yaw = action_localization_pose.yaw * DEG2RAD;
    BaseMove_P2P(field_speed_x * cosf(robot_yaw) + field_speed_y * sinf(robot_yaw),
                 field_speed_y * cosf(robot_yaw) - field_speed_x * sinf(robot_yaw),
                 rotate_speed);
    return 0;
}

uint8_t Action_Ring_Align(float error_x,
                          float error_y,
                          float kp,
                          float speed_max,
                          float threshold)
{
    float speed;

    if ((!isfinite(error_x)) || (!isfinite(error_y)) ||
        (!isfinite(kp)) || (!isfinite(speed_max)) || (!isfinite(threshold)) ||
        (kp <= 0.0f) || (speed_max <= 0.0f) || (threshold < 0.0f)) {
        return 0;
    }

    speed = sqrtf(error_x * error_x + error_y * error_y);
    if (speed <= threshold) {
        BaseMove_P2P(0.0f, 0.0f, 0.0f);
        return 1;
    }

    error_x *= kp;
    error_y *= kp;
    speed = sqrtf(error_x * error_x + error_y * error_y);
    if (speed > speed_max) {
        error_x = error_x * speed_max / speed;
        error_y = error_y * speed_max / speed;
    }

    BaseMove_P2P(error_x, error_y, 0.0f);
    return 0;
}

static float Action_Localization_Limit_Angle(float angle)
{
    angle = fmodf(angle, 360.0f);
    if (angle > 180.0f) {
        angle -= 360.0f;
    } else if (angle <= -180.0f) {
        angle += 360.0f;
    }
    return angle;
}
