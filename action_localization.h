#ifndef ACTION_LOCALIZATION_H_
#define ACTION_LOCALIZATION_H_

#include <stdint.h>

#define ACTION_POSITION_ERR_MM     5.0f
#define ACTION_YAW_ERR_DEG         2.0f
#define ACTION_MOVE_KP             1.0f
#define ACTION_YAW_KP              4.0f
#define ACTION_MOVE_SPEED_DEFAULT  500.0f
#define ACTION_ROTATE_SPEED_DEFAULT 300.0f

typedef struct
{
    float x;
    float y;
    float yaw;
} Action_Pose;

extern volatile Action_Pose action_localization_pose;

void Action_Localization_Init(void);
void Action_Localization_Update(void);
uint8_t Action_Localization_P2P(float target_x,
                                float target_y,
                                float target_yaw,
                                float move_speed_max,
                                float rotate_speed_max);

/**
 * @brief 根据底盘坐标系中的视觉偏差做一次比例精定位。
 * @return 误差进入threshold返回1，否则返回0。
 */
uint8_t Action_Ring_Align(float error_x,
                          float error_y,
                          float kp,
                          float speed_max,
                          float threshold);

#endif
