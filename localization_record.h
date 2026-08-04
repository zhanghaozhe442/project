#ifndef LOCALIZATION_RECORD_H_
#define LOCALIZATION_RECORD_H_

#include "rcs.h"

typedef struct
{
    float command_x;
    float command_y;
    float command_yaw;

    float chassis_x;
    float chassis_y;
    float chassis_yaw;

    float action_x;
    float action_y;
    float gyro_yaw;

    float ring_1_3_angle;
    float ring_2_error_x;
    float ring_2_error_y;
} Localization_Record_Debug;

extern volatile Localization_Record_Debug localization_record_debug;

void Localization_Record_Update(void);
int Chassis_Calibration_P2P(float target_x,
                            float target_y,
                            float target_yaw,
                            DacePID_Struct *pid_x,
                            DacePID_Struct *pid_y,
                            DacePID_Struct *pid_yaw);

#endif
