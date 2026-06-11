#ifndef __DATA_PROCESS_H
#define __DATA_PROCESS_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

//struct--------------------------------------------------------------------------
/**
 * ! 相关结构体定义内容
typedef struct{
    float output;
    uint32_t 中间变量;
    uint32_t ...
    uint32_t ...
    bool initialize_flag;
    bool first_calculate_flag;
} 相关名称_Struct;
 */

//* 递归均值计算结构体
typedef struct{
    float mean;
    uint32_t count;
    bool initialize_flag;
}RecursiveMeanStruct;

//* 一阶低通滤波结构体
typedef struct{
    float filter_data;
    float Tf;
    bool initialize_flag;
    bool first_calculate_flag;
}LowPassFilter1Struct;

//* 一维卡尔曼滤波结构体
typedef struct{
    float last_P;       //上一时刻后验估计协方差
    float now_P;        //当前时刻后验估计协方差
    float prediction;   //预测值 即filter_data
    float Kg;           //卡尔曼增益
    float Q;            //过程噪声协方差
    float R;            //测量噪声协方差
    bool initialize_flag;
}KalmanFilterStruct;







//function-------------------------------------------------------------------------------------------------------------------------



//限幅函数
float constrain_float(float num, float low, float high);
//限幅函数
uint16_t constrain_uin16_t(uint16_t num, uint16_t low, uint16_t high);
uint16_t constrain_in16_t(int16_t num, int16_t low, int16_t high);

float value_wrap_float(float num, float min, float max);


//一阶低通滤波（简化）
//alpha越大，越靠近新值
float lp_filter_1_init(float data, float alpha);






//------------------------------------------------------------------------------------------------------------
//说明 递归均值
//用法 recursive_mean(数据float data, 递归均值句柄Recursive_Mean_Struct* mean_struct_handle);
//返回 true正常 false空句柄

bool recursive_mean(float data, RecursiveMeanStruct* mean_struct_handle);
//------------------------------------------------------------------------------------------------------------




//------------------------------------------------------------------------------------------------------------
//----------------------------------------------------------------------
//Tf取值参考
/*alpha表
    Tf\dt   0.001   0.002   0.005   0.010   0.020   0.050   0.100
    0.001   0.50    0.33    0.17    0.09    0.05    0.02    0.01
    0.002   0.67    0.50    0.29    0.17    0.09    0.04    0.02
    0.005   0.83    0.71    0.50    0.33    0.20    0.09    0.05
    0.010   0.91    0.83    0.67    0.50    0.33    0.17    0.09
    0.020   0.95    0.91    0.80    0.67    0.50    0.29    0.17
    0.050   0.98    0.96    0.91    0.83    0.71    0.50    0.33
    0.100   0.99    0.98    0.95    0.91    0.83    0.67    0.50
* 陀螺仪    0.80-0.97
* 加速度计  0.91-0.98
*/
//----------------------------------------------------------------------
//说明 一阶低通滤波初始化
//用法 low_pass_filter_init(滤波实际常数float Tf, 一阶低通滤波句柄LowPassFilter1Struct* filter_data_struct_handle);
//返回 true正常 false空句柄
bool low_pass_filter_1_init(float Tf, LowPassFilter1Struct* filter_data_struct_handle);
//----------------------------------------------------------------------
//说明 一阶低通滤波
//用法 low_pass_filter_1 (数据float data, 时间间隔float deltaT, 一阶低通滤波句柄LowPassFilter1Struct* filter_data_struct_handle);
//返回 true正常 false空句柄/未初始化
bool low_pass_filter_1 (float data, float deltaT, LowPassFilter1Struct* filter_data_struct_handle);
//------------------------------------------------------------------------------------------------------------



//------------------------------------------------------------------------------------------------------------
//----------------------------------------------------------------------
//说明 简化一维卡尔曼滤波初始化
//用法 kalman_filter_init((float last_P, float Q, float R,一阶低通滤波句柄LowPassFilter1Struct* filter_data_struct_handle);
//返回 true正常 false空句柄
//注意 last_P + R 不为0， 一般0.02f, 0.001f, 0.5f
bool kalman_filter_init(float last_P, float Q, float R, KalmanFilterStruct* filter_data_struct_handle);
//----------------------------------------------------------------------
//说明 简化一维卡尔曼滤波
//用法 kalman_filter(数据float data, 一维卡尔曼滤波句柄KalmanFilterStruct* filter_data_struct_handle)
//返回 true正常 false除数为0
//注意 先初始化
bool kalman_filter(float data, KalmanFilterStruct* filter_data_struct_handle);


//------------------------------------------------------------------------------------------------------------






//------------------------------------------------------------------------------------------------------------
//说明 PID算法函数

typedef struct{
    float Kp;
    float Ki;
    float Kd;

    float error;
    float last_error;

    float integral;
    float integral_limit;

    float derivative;
    float derivative_limit;

    float output;
    float output_limit;
    
    uint8_t initialize_flag;

}PidControl_Handle;

void pid_parameter_init(float Kp, float Ki, float Kd, float integral_limit, float derivative_limit, float output_limit, PidControl_Handle* handle_ptr);
bool pid_control_calculate(float dt, float error, PidControl_Handle* handle_ptr);



//------------------------------------------------------------------------------------------------------------

//说明 四元数结构体
typedef struct{
    float w;
    float x;
    float y;
    float z;
}Quaternion;


Quaternion quaternion_normalize(Quaternion q0);
//说明 四元数计算
//传入单位四元数q 单位向量v0
Quaternion quaternion_conjugate(Quaternion q);
//四元数乘法运算
Quaternion quaternion_calculate(Quaternion q, Quaternion v0);
//四元数变换 用q
Quaternion quaternion_Transformation(Quaternion q, Quaternion v0);
//四元数变换 用θ rad/s      运算顺序：先qxvqx逆 再qyvqy逆 再qzvqz逆
Quaternion quaternion_Transformation_rad(float theta_x, float theta_y, float theta_z, Quaternion v0);
//四元数变换 用θ °/s        运算顺序：先qxvqx逆 再qyvqy逆 再qzvqz逆
Quaternion quaternion_Transformation_degree(float theta_x, float theta_y, float theta_z, Quaternion v0);
#endif