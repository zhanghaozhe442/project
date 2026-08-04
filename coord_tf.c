#include "coord_tf.h"
#include "mechanism_control.h"
#include "action_localization.h"

/*
 * 坐标约定：
 * 相机系C：x向图像右，y向图像下，z沿镜头光轴向前。
 * 云台系T：x沿伸缩方向，y为水平侧向，z向上。
 *
 * 固定安装姿态：绕云台x轴为0度，绕云台y轴为90度，镜头朝地面。
 * c2g_r先完成这个固定轴变换，再叠加绕云台z轴的小安装偏角。
 * c2g_t表示相机光心在云台系中的固定位置。
 */
float c2g_r[3][3] =
{
    {0.0f, 1.0f,  0.0f},
    {1.0f, 0.0f,  0.0f},
    {0.0f, 0.0f, -1.0f}
};

/* 相机光心在云台系中的位置，单位mm；高度未知，标定后填写。 */
float c2g_t[3];

/* 相机只保留绕云台z轴的安装偏角，单位度。 */
float cam_yaw;

/* 伸缩、升降为零时，夹爪中心在云台系中的位置，单位mm。 */
float grip_org[3];

/* 每一度RM2006转子角度对应的机构位移，单位mm/deg。 */
float ext_k;
float lift_k;

/* 云台转轴在底盘坐标系中的位置，单位mm。 */
float gim_pos[3];

/* 舵机零度相对底盘正前方的偏角和转动方向。 */
float gim_zero;
float gim_dir = 1.0f;

/**
 * @brief 将相机z轴安装偏角转换为相机系到云台系的旋转矩阵。
 * @note c2g_r = Rz(yaw) * R_vertical。
 */
void Cam_Set_Yaw(float yaw)
{
    float c = cosf(yaw * DEG2RAD);
    float s = sinf(yaw * DEG2RAD);

    cam_yaw = yaw;

    c2g_r[0][0] = -s;
    c2g_r[0][1] =  c;
    c2g_r[0][2] =  0.0f;
    c2g_r[1][0] =  c;
    c2g_r[1][1] =  s;
    c2g_r[1][2] =  0.0f;
    c2g_r[2][0] =  0.0f;
    c2g_r[2][1] =  0.0f;
    c2g_r[2][2] = -1.0f;
}

/**
 * @brief 相机坐标转换到云台坐标。
 * @note 该变换包含相机高度、水平安装偏移和绕云台z轴的安装偏角。
 */
Vec3 Cam_To_Gim(Vec3 cam)
{
    Vec3 gim;

    gim.x = c2g_r[0][0] * cam.x + c2g_r[0][1] * cam.y +
            c2g_r[0][2] * cam.z + c2g_t[0];
    gim.y = c2g_r[1][0] * cam.x + c2g_r[1][1] * cam.y +
            c2g_r[1][2] * cam.z + c2g_t[1];
    gim.z = c2g_r[2][0] * cam.x + c2g_r[2][1] * cam.y +
            c2g_r[2][2] * cam.z + c2g_t[2];
    return gim;
}

Vec3 Cam_To_Grip(Vec3 cam)
{
    Vec3 obj = Cam_To_Gim(cam);
    Vec3 err;

    /* RM2006反馈为转子角度，乘标定比例后得到绝对伸缩/升降距离。 */
    float ext = MotorNode_Get_Angle(&ext_motor) * ext_k;
    float lift = MotorNode_Get_Angle(&lift_motor) * lift_k;

    /*
     * 摄像头和夹爪共同跟随云台旋转，所以局部误差中不再重复旋转云台角。
     * 两者的相对变化只来自伸缩和升降，结果原点位于当前夹爪中心。
     */
    err.x = obj.x - (grip_org[0] + ext);
    err.y = obj.y - grip_org[1];
    err.z = obj.z - (grip_org[2] + lift);
    return err;
}

Vec3 Cam_Vec_To_Base(Vec3 cam)
{
    Vec3 gim;
    Vec3 base;
    float yaw = (gim_dir * gimbal_servo.Servo_angle + gim_zero) * DEG2RAD;
    float c = cosf(yaw);
    float s = sinf(yaw);

    /* 偏差是向量，因此这里只乘旋转矩阵，不能加入c2g_t。 */
    gim.x = c2g_r[0][0] * cam.x + c2g_r[0][1] * cam.y + c2g_r[0][2] * cam.z;
    gim.y = c2g_r[1][0] * cam.x + c2g_r[1][1] * cam.y + c2g_r[1][2] * cam.z;
    gim.z = c2g_r[2][0] * cam.x + c2g_r[2][1] * cam.y + c2g_r[2][2] * cam.z;

    base.x = c * gim.x - s * gim.y;
    base.y = s * gim.x + c * gim.y;
    base.z = gim.z;
    return base;
}

Vec3 Cam_To_World(Vec3 cam)
{
    Vec3 obj = Cam_To_Gim(cam);
    Vec3 world;
    /* 底盘Yaw来自外部陀螺仪；云台角在转换到场地系时必须继续叠加。 */
    float base_yaw = action_localization_pose.yaw * DEG2RAD;
    float gim_yaw = (gim_dir * gimbal_servo.Servo_angle + gim_zero) * DEG2RAD;
    float cb = cosf(base_yaw);
    float sb = sinf(base_yaw);
    float cg = cosf(base_yaw + gim_yaw);
    float sg = sinf(base_yaw + gim_yaw);
    float gx;
    float gy;

    /* gim_pos先跟随底盘Yaw旋转，得到云台转轴的场地绝对位置。 */
    gx = action_localization_pose.x + cb * gim_pos[0] - sb * gim_pos[1];
    gy = action_localization_pose.y + sb * gim_pos[0] + cb * gim_pos[1];

    /* 云台系目标再按照“底盘Yaw + 云台角”旋转到场地系。 */
    world.x = gx + cg * obj.x - sg * obj.y;
    world.y = gy + sg * obj.x + cg * obj.y;
    world.z = gim_pos[2] + obj.z;
    return world;
}
