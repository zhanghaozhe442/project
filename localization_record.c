#include "localization_record.h"

volatile Localization_Record_Debug localization_record_debug;

//@name: Localization_Record_Update
//@brief: 实时记录底盘里程计、Action和外部陀螺仪原始数据，不进行换算或修正
void Localization_Record_Update(void)
{
    localization_record_debug.chassis_x   = Get_GPS_X();
    localization_record_debug.chassis_y   = Get_GPS_Y();
    localization_record_debug.chassis_yaw = Get_GPS_Z();
    localization_record_debug.action_x    = Get_GPS_Action_X();
    localization_record_debug.action_y    = Get_GPS_Action_Y();
    localization_record_debug.gyro_yaw    = Get_Gyro_Z();
}

//@name: Chassis_Calibration_P2P
//@brief: 使用现有底盘里程计移动到目标位姿（用于车体标定校正）
//@return: 到达返回1，移动中返回99，与Point2Point_Dace保持一致
int Chassis_Calibration_P2P(float target_x,
                            float target_y,
                            float target_yaw,
                            DacePID_Struct *pid_x,
                            DacePID_Struct *pid_y,
                            DacePID_Struct *pid_yaw)
{
    float output_speed_x;
    float output_speed_y;
    float output_speed_yaw;
    float chassis_speed_x;
    float chassis_speed_y;
    float chassis_yaw;

    localization_record_debug.command_x   = target_x;
    localization_record_debug.command_y   = target_y;
    localization_record_debug.command_yaw = target_yaw;
    Localization_Record_Update();

    output_speed_x   = DacePID_Normal_Ctrl(target_x, localization_record_debug.chassis_x, pid_x);
    output_speed_y   = DacePID_Normal_Ctrl(target_y, localization_record_debug.chassis_y, pid_y);
    output_speed_yaw = DacePID_Normal_Ctrl(target_yaw, localization_record_debug.chassis_yaw, pid_yaw);

    chassis_yaw     = localization_record_debug.chassis_yaw * DEG2RAD;
    chassis_speed_x = output_speed_x * cosf(chassis_yaw) + output_speed_y * sinf(chassis_yaw);
    chassis_speed_y = output_speed_y * cosf(chassis_yaw) - output_speed_x * sinf(chassis_yaw);
    BaseMove_P2P(chassis_speed_x, chassis_speed_y, output_speed_yaw);

    if ((fabsf(localization_record_debug.chassis_x - target_x) < 3.0f) &&
        (fabsf(localization_record_debug.chassis_y - target_y) < 3.0f) &&
        (fabsf(localization_record_debug.chassis_yaw - target_yaw) < 3.0f)) {
        return 1;
    }
    return 99;
}
