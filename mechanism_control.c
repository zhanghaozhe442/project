#include "mechanism_control.h"

/* 五个机构设备，可直接加入Keil Watch查看当前角度。 */
PWM_Device_t gimbal_servo;
PWM_Device_t tray_servo;
Motor_Ctrl_Node ext_motor;
Motor_Ctrl_Node lift_motor;
PWM_Device_t claw_servo;

volatile Mech_Pose ring_tar[3];
volatile uint8_t ring_tar_ok;
float ring_lift;           /* 圆环放置时的升降电机绝对角度，标定后填写 */

/* 两个RM2006使用的速度环和角度环。 */
static PID_Struct ext_spd_pid;
static PID_Struct ext_ang_pid;
static PID_Struct lift_spd_pid;
static PID_Struct lift_ang_pid;

/* 三个舵机的绝对目标角度。 */
static float gimbal_tar;
static float tray_tar;
static float claw_tar;

/* 每次开始调试流程时记录的起始角度，用于抓取后复位。 */
static float gimbal_start;
static float ext_start;
static float lift_start;

/* 调试前可在Keil Watch中填写，默认零值不会主动移动机构。 */
float dbg_gimbal;          /* 云台抓取时的相对角度，单位：度 */
float dbg_ext;             /* 伸缩电机相对角度，单位：电机转子度数 */
float dbg_lift;            /* 升降电机下降相对角度，方向由正负号决定 */
float dbg_tray;            /* 物料盘放置一个物料后的相对转角，单位：度 */
float dbg_store_lift;      /* 抓到物料后向车载物料盘下降的相对角度 */
float dbg_open;            /* 夹爪张开角度，单位：度 */
float dbg_close;           /* 夹爪闭合角度，单位：度 */
float dbg_err = 10.0f;     /* RM2006到位允许误差，单位：电机转子度数 */

/*
 * 固定角度抓取流程：
 * 张开夹爪 -> 云台转向 -> 伸出 -> 下降 -> 夹紧 -> 抬起 -> 收回
 * -> 云台复位 -> 物料盘转动 -> 下降放置 -> 张开夹爪 -> 抬起 -> 完成
 *
 * grab_state在Keil Watch中的数值与下列顺序一致。
 */
enum
{
    GRAB_IDLE = 0,  /* 0：空闲 */
    GRAB_OPEN,      /* 1：等待夹爪张开 */
    GRAB_GIMBAL,    /* 2：等待云台转向抓取位置 */
    GRAB_EXT,       /* 3：等待伸缩机构伸出 */
    GRAB_DOWN,      /* 4：等待升降机构下降 */
    GRAB_CLOSE,     /* 5：等待夹爪闭合 */
    GRAB_UP,        /* 6：等待升降机构抬回起点 */
    GRAB_BACK,      /* 7：等待伸缩机构收回起点 */
    GRAB_HOME,      /* 8：等待云台回到起始角度 */
    GRAB_TRAY,      /* 9：等待物料盘转到放置位置 */
    GRAB_PDOWN,     /* 10：等待升降机构下降到放置高度 */
    GRAB_POPEN,     /* 11：等待夹爪张开放下物料 */
    GRAB_PUP,       /* 12：等待升降机构抬回起点 */
    GRAB_DONE       /* 13：发送完成响应 */
};

/* 当前调试状态，数值含义见上方状态表。 */
volatile uint8_t grab_state;
volatile uint8_t grab_done;

/**
 * @brief 初始化五个机构设备，不下发运动命令。
 */
void Mech_Init(void)
{
    Servo_Init_MG996r(&gimbal_servo, TIMER2_MAP, 0, 270.0f, 0.0f);
    Servo_Init_MG996r(&tray_servo, TIMER2_MAP, 2, 270.0f, 0.0f);
    Servo_Init_MG996r(&claw_servo, TIMER2_MAP, 3, 180.0f, 0.0f);

    ext_motor.Motor_Type = RMESC_M2006;
    lift_motor.Motor_Type = RMESC_M2006;
    MotorNode_Init_C610(CAN_GROUP_1, 5, &ext_motor);
    MotorNode_Init_C610(CAN_GROUP_1, 6, &lift_motor);

    ext_spd_pid = PID_Get_RM2006_Speed_Pid();
    ext_ang_pid = PID_Get_RM3508_Angle_Pid();
    lift_spd_pid = PID_Get_RM2006_Speed_Pid();
    lift_ang_pid = PID_Get_RM3508_Angle_Pid();

    MotorNode_Add_SpeedPid(&ext_motor, &ext_spd_pid);
    MotorNode_Add_AnglePid(&ext_motor, &ext_ang_pid);
    MotorNode_Add_SpeedPid(&lift_motor, &lift_spd_pid);
    MotorNode_Add_AnglePid(&lift_motor, &lift_ang_pid);

    MotorNode_Add(CAN_GROUP_1, &ext_motor);
    MotorNode_Add(CAN_GROUP_1, &lift_motor);
    Motor_Init();

    gimbal_tar = gimbal_servo.Servo_angle;
    tray_tar = tray_servo.Servo_angle;
    claw_tar = claw_servo.Servo_angle;
}

void Gimbal_Move_Rel(float delta_angle)
{
    /* 相对角度只在调用时计算一次，并限制在舵机有效范围内。 */
    gimbal_tar = gimbal_servo.Servo_angle + delta_angle;
    if (gimbal_tar < 0.0f) {
        gimbal_tar = 0.0f;
    } else if (gimbal_tar > gimbal_servo.Servo_Max_Angle) {
        gimbal_tar = gimbal_servo.Servo_Max_Angle;
    }
}

void Ext_Move_Rel(float delta_angle)
{
    /* RM2006编码器角度以上电位置为零点。 */
    ext_motor.Out_Angle = MotorNode_Get_Angle(&ext_motor) + delta_angle;
}

void Lift_Move_Rel(float delta_angle)
{
    /* delta_angle的正负号决定升降方向。 */
    lift_motor.Out_Angle = MotorNode_Get_Angle(&lift_motor) + delta_angle;
}

void Mech_Update(void)
{
    /* 舵机逐周期靠近各自目标角度。 */
    eva_angle(&gimbal_servo, gimbal_tar);
    eva_angle(&tray_servo, tray_tar);
    eva_angle(&claw_servo, claw_tar);

    /* 更新两个RM2006角度环，同一CAN组每周期只统一执行一次。 */
    MotorNode_Update_Angle(ext_motor.Out_Angle, &ext_motor);
    MotorNode_Update_Angle(lift_motor.Out_Angle, &lift_motor);
    MotorList_Excute(CAN_GROUP_1);
}

void Grab_Start(void)
{
    /* 保存本轮起点，后续抬升、收回和云台复位都回到这些角度。 */
    gimbal_start = gimbal_servo.Servo_angle;
    ext_start = MotorNode_Get_Angle(&ext_motor);
    lift_start = MotorNode_Get_Angle(&lift_motor);
    claw_tar = dbg_open;
    grab_done = 0U;
    grab_state = GRAB_OPEN;
}

uint8_t Grab_Start_Vision(Vec3 cam)
{
    Vec3 obj = Cam_To_Gim(cam);
    float radius;
    float gim;
    float ext;
    float lift;

    if ((fabsf(ext_k) < FLOAT_ZERO) || (fabsf(lift_k) < FLOAT_ZERO) ||
        (fabsf(gim_dir) < FLOAT_ZERO)) {
        return 0U;
    }

    radius = sqrtf(obj.x * obj.x + obj.y * obj.y);
    gim = atan2f(obj.y, obj.x) * RAD2DEG / gim_dir;
    ext = (radius - grip_org[0]) / ext_k;
    lift = (obj.z - grip_org[2]) / lift_k;
    if ((!isfinite(gim)) || (!isfinite(ext)) || (!isfinite(lift)) ||
        (gimbal_servo.Servo_angle + gim < 0.0f) ||
        (gimbal_servo.Servo_angle + gim > gimbal_servo.Servo_Max_Angle)) {
        return 0U;
    }

    /* 将绝对目标换成现有抓取状态机使用的相对运动量。 */
    dbg_gimbal = gim;
    dbg_ext = ext - MotorNode_Get_Angle(&ext_motor);
    dbg_lift = lift - MotorNode_Get_Angle(&lift_motor);
    Grab_Start();
    return 1U;
}

void Grab_Update(void)
{
    /* 先执行上一周期设置的目标，再判断是否可以进入下一步。 */
    Mech_Update();

    switch (grab_state) {
    case GRAB_IDLE:
        break;

    /* 夹爪张开后，开始转动云台。 */
    case GRAB_OPEN:
        if (fabsf(claw_servo.Servo_angle - claw_tar) < 0.5f) {
            Gimbal_Move_Rel(dbg_gimbal);
            grab_state = GRAB_GIMBAL;
        }
        break;

    /* 云台到位后，设置伸缩机构相对目标。 */
    case GRAB_GIMBAL:
        if (fabsf(gimbal_servo.Servo_angle - gimbal_tar) < 0.5f) {
            Ext_Move_Rel(dbg_ext);
            grab_state = GRAB_EXT;
        }
        break;

    /* 伸缩到位后，设置下降相对目标。 */
    case GRAB_EXT:
        if (fabsf(MotorNode_Get_Angle(&ext_motor) - ext_motor.Out_Angle) < dbg_err) {
            Lift_Move_Rel(dbg_lift);
            grab_state = GRAB_DOWN;
        }
        break;

    /* 下降到位后，闭合夹爪。 */
    case GRAB_DOWN:
        if (fabsf(MotorNode_Get_Angle(&lift_motor) - lift_motor.Out_Angle) < dbg_err) {
            claw_tar = dbg_close;
            grab_state = GRAB_CLOSE;
        }
        break;

    /* 夹爪闭合后，升降机构回到本轮起始角度。 */
    case GRAB_CLOSE:
        if (fabsf(claw_servo.Servo_angle - claw_tar) < 0.5f) {
            lift_motor.Out_Angle = lift_start;
            grab_state = GRAB_UP;
        }
        break;

    /* 抬升到位后，伸缩机构回到本轮起始角度。 */
    case GRAB_UP:
        if (fabsf(MotorNode_Get_Angle(&lift_motor) - lift_motor.Out_Angle) < dbg_err) {
            ext_motor.Out_Angle = ext_start;
            grab_state = GRAB_BACK;
        }
        break;

    /* 伸缩收回后，云台回到本轮起始角度。 */
    case GRAB_BACK:
        if (fabsf(MotorNode_Get_Angle(&ext_motor) - ext_motor.Out_Angle) < dbg_err) {
            gimbal_tar = gimbal_start;
            grab_state = GRAB_HOME;
        }
        break;

    /* 云台复位后，物料盘转动一个调试角度。 */
    case GRAB_HOME:
        if (fabsf(gimbal_servo.Servo_angle - gimbal_tar) < 0.5f) {
            tray_tar = tray_servo.Servo_angle + dbg_tray;
            grab_state = GRAB_TRAY;
        }
        break;

    /* 物料盘到位后，再次下降到放置高度。 */
    case GRAB_TRAY:
        if (fabsf(tray_servo.Servo_angle - tray_tar) < 0.5f) {
            Lift_Move_Rel(dbg_store_lift);
            grab_state = GRAB_PDOWN;
        }
        break;

    /* 到达放置高度后，张开夹爪。 */
    case GRAB_PDOWN:
        if (fabsf(MotorNode_Get_Angle(&lift_motor) - lift_motor.Out_Angle) < dbg_err) {
            claw_tar = dbg_open;
            grab_state = GRAB_POPEN;
        }
        break;

    /* 物料放下后，升降机构回到本轮起始角度。 */
    case GRAB_POPEN:
        if (fabsf(claw_servo.Servo_angle - claw_tar) < 0.5f) {
            lift_motor.Out_Angle = lift_start;
            grab_state = GRAB_PUP;
        }
        break;

    /* 升降复位后进入完成状态。 */
    case GRAB_PUP:
        if (fabsf(MotorNode_Get_Angle(&lift_motor) - lift_motor.Out_Angle) < dbg_err) {
            grab_state = GRAB_DONE;
        }
        break;

    /* 只上报机构完成，串口响应由视觉命令执行层统一发送。 */
    case GRAB_DONE:
        grab_done = 1U;
        grab_state = GRAB_IDLE;
        break;

    default:
        grab_state = GRAB_IDLE;
        break;
    }
}

uint8_t Ring_Save_3(Vec3 left, Vec3 middle, Vec3 right)
{
    Vec3 cam[3] = {left, middle, right};
    Mech_Pose tar[3];
    Vec3 obj;
    float delta;
    uint8_t i;

    ring_tar_ok = 0U;
    if ((fabsf(ext_k) < FLOAT_ZERO) || (fabsf(gim_dir) < FLOAT_ZERO)) {
        return 0U;
    }

    for (i = 0U; i < 3U; i++) {
        /* 三个圆心必须在云台未离开观察位时一次性换成绝对机构目标。 */
        obj = Cam_To_Gim(cam[i]);
        delta = atan2f(obj.y, obj.x) * RAD2DEG / gim_dir;
        tar[i].gim = gimbal_servo.Servo_angle + delta;
        tar[i].ext = (sqrtf(obj.x * obj.x + obj.y * obj.y) - grip_org[0]) / ext_k;
        tar[i].lift = ring_lift;

        if ((!isfinite(tar[i].gim)) || (!isfinite(tar[i].ext)) ||
            (tar[i].gim < 0.0f) ||
            (tar[i].gim > gimbal_servo.Servo_Max_Angle)) {
            return 0U;
        }
    }

    for (i = 0U; i < 3U; i++) {
        ring_tar[i].gim = tar[i].gim;
        ring_tar[i].ext = tar[i].ext;
        ring_tar[i].lift = tar[i].lift;
    }
    ring_tar_ok = 0x07U;
    return 1U;
}
