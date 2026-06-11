#ifndef __IMU_POSTURE_H
#define __IMU_POSTURE_H


//! 方向确定：右手系，
//! 竖直向上为z轴正方向(up), 机体正方向为y轴正方向(forward), 机体右为x轴正方向(left)  来调整三轴宏定义
//? 欧拉角、四元数法的不同累加顺序会造成不同的解算结果 所以要找到与姿态角效果一致的欧拉角、四元数法累加顺序

#include "zf_common_headfile.h"
#include "utils/data_process.h"




//* imu数据 获取->补偿->滤波->单位换算------------------------------------------------------------------------------

//define-------------------------------------------------------------------------------------------------------------------
#define IMU_TYPE_USE 1      //0为使用imu660ra 1为使用imu660rb
#define FILTER_WAY 1        //数据处理时采用的滤波方法 0一阶低通滤波 1卡尔曼滤波 2不滤波
#define TF 0.005f           //一阶低通滤波时间常数
//#define deltaT 0.001f   //时间间隔，一般要调用计时器算时间间隔，由于使用周期中断，这里定为0.001s //* 目前改为实时计算时间间隔
#define imu_transition_factor_acc   1/imu660ra_transition_factor[0]     //加速度单位换算系数
#define imu_transition_factor_gyro  1/imu660ra_transition_factor[1]     //角速度单位换算系数        结合zf_device_imu660ra.h

//struct-------------------------------------------------------------------------------------------------------------------

//说明 轴数据结构体
//数据 原始数值、初始平均误差、初始误差补偿值、滤波后数值、处理后数值
//注意 acc加速度计 一般不计算offset_compensate
typedef struct{
    int16_t raw_data;       //原始数值
    RecursiveMeanStruct raw_offset;     //初始平均误差结构体
    float offset_compensate;        //初始误差补偿
#if FILTER_WAY == 1
    KalmanFilterStruct filter_struct;
#else
    LowPassFilter1Struct filter_struct;   //滤波数据结构体
#endif
    float filter_data;      //滤波后数值
    float last_data;        //处理后数值
}ImuAxisData;  

//说明 各个传感器数据结构体，一般分x y z 轴
typedef struct{
    ImuAxisData x;
    ImuAxisData y;
    ImuAxisData z;
}Imu3Axis;

//说明 传感器数据 三轴加速度+三轴角速度
typedef struct{
    Imu3Axis acc;
    Imu3Axis gyro;
}ImuData;

//extern-------------------------------------------------------------------------------------------------------------------
extern ImuData imu_data;
extern int16 imu660ra_acc_x, imu660ra_acc_y, imu660ra_acc_z;                    // 三轴加速度计数据     ACC  (accelerometer 加速度计)
extern int16 imu660ra_gyro_x, imu660ra_gyro_y, imu660ra_gyro_z;                 // 三轴陀螺仪数据      GYRO (陀螺仪)
extern int16 imu660rb_acc_x, imu660rb_acc_y, imu660rb_acc_z;                    // 三轴加速度计数据     ACC  (accelerometer 加速度计)
extern int16 imu660rb_gyro_x, imu660rb_gyro_y, imu660rb_gyro_z;                 // 三轴陀螺仪数据      GYRO (陀螺仪)

//function-------------------------------------------------------------------------------------------------------------------

//说明 获取imu处理完成的数据
void imu_get_data_last(void);
//说明 初始数据补偿值自计算函数
//注意 如果需要使用，在初始化后将imu静止约0.5s
bool imu_calculate_offset(void);
//说明 imu初始化//说明 imu初始化
void imu_init(void);                

//* 姿态解算---------------------------------------------------------------------------------------------------------------------
//* 使用imu660ra,用处理后数据进行姿态解算
//* 俯仰角Pitch   横滚角Roll  偏航角Yaw

//define-------------------------------------------------------------------------------------------------------------------
#if IMU_TYPE_USE
#define ACC_X_ADJUST  imu660rb_acc_z
#define ACC_Y_ADJUST  -imu660rb_acc_x
#define ACC_Z_ADJUST imu660rb_acc_y

#define GYRO_X_ADJUST  -imu660rb_gyro_z
#define GYRO_Y_ADJUST  imu660rb_gyro_x
#define GYRO_Z_ADJUST -imu660rb_gyro_y
#else
#define ACC_X_ADJUST -imu660ra_acc_x
#define ACC_Y_ADJUST imu660ra_acc_y
#define ACC_Z_ADJUST imu660ra_acc_z

#define GYRO_X_ADJUST imu660ra_gyro_x
#define GYRO_Y_ADJUST -imu660ra_gyro_y
#define GYRO_Z_ADJUST -imu660ra_gyro_z
#endif
//struct-------------------------------------------------------------------------------------------------------------------

//说明 陀螺仪、加速度仪互补计算的欧拉角
//补充 这里的gyro累加角度误差较大，一般不用
typedef struct{
    float acc_pitch;
    float acc_roll;
    //float acc_yaw;
    float gyro_pitch;
    float gyro_roll;
    float gyro_yaw; 
    float pitch;
    float roll;
    float yaw;
    uint32_t current_tim;   //单位us
    float deltaT;   //单位s
}EulerAngle_Complement;


//说明 陀螺仪、加速度仪通过四元数法获得的欧拉角
typedef struct{
    Quaternion q;
    float pitch;
    float roll;
    float yaw;
    float Kp;
    uint32_t current_tim;
    float deltaT;
}EulerAngle_Quaternions;

//extern-------------------------------------------------------------------------------------------------------------------
extern EulerAngle_Complement euler_angle_c;
extern EulerAngle_Quaternions euler_angle_q;
extern float ACCtoGYRO_factor;
extern uint8_t calculate_ACCtoGYRO_factor_success_flag;
//function-------------------------------------------------------------------------------------------------------------------

//说明 计算欧拉角
void imu_calculate_euler_angle_c(void);

//说明 角速度欧拉角和加速度欧拉角匹配系数计算
bool imu_calculate_euler_angle_c_ACCtoGYRO_factor(void);

//说明 四元数更新
void imu_quaternion_update(void);

//说明 四元数转欧拉角
void imu_calculate_euler_angle_q(void);

void imu_calculate_euler_angle_Q(void);

#endif



















