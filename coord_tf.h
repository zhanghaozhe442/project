#ifndef COORD_TF_H_
#define COORD_TF_H_

typedef struct
{
    float x;
    float y;
    float z;
} Vec3;

/* 相机到云台的固定外参：P_gim = c2g_r * P_cam + c2g_t。 */
extern float c2g_r[3][3];
extern float c2g_t[3];

/* 相机固定俯视，只保留绕云台z轴的安装偏角，单位：度。 */
extern float cam_yaw;

/* 夹爪零位、RM2006角度/毫米比例和云台安装参数。 */
extern float grip_org[3];
extern float ext_k;
extern float lift_k;
extern float gim_pos[3];
extern float gim_zero;
extern float gim_dir;

/**
 * @brief 根据相机绕云台z轴的安装偏角更新c2g_r。
 * @param yaw 相机画面相对云台方向的小偏角，单位：度。
 * @note x=0、y=90度的固定俯视姿态已包含在R_vertical中。
 */
void Cam_Set_Yaw(float yaw);

/** @brief 将视觉输出的相机坐标转换到随云台旋转的坐标系。 */
Vec3 Cam_To_Gim(Vec3 cam);

/** @brief 计算物料相对当前夹爪中心的位置，结果轴方向与云台系一致。 */
Vec3 Cam_To_Grip(Vec3 cam);

/** @brief 只旋转相机偏差向量到底盘坐标，不叠加相机和云台安装位置。 */
Vec3 Cam_Vec_To_Base(Vec3 cam);

/** @brief 将物料坐标转换到场地绝对坐标系。 */
Vec3 Cam_To_World(Vec3 cam);

#endif
