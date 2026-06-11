#include "data_process.h"
#include <math.h>




//限幅函数
float constrain_float(float num, float low, float high)
{
  if (num > high)return high;
  else if (num <low)return low;
  else return num;
}
//限幅函数
uint16_t constrain_uin16_t(uint16_t num, uint16_t low, uint16_t high)
{
  if (num > high)return high;
  else if (num <low)return low;
  else return num;
}


uint16_t constrain_in16_t(int16_t num, int16_t low, int16_t high)
{
  if (num > high)return high;
  else if (num <low)return low;
  else return num;
}






//到对应区间
float value_wrap_float(float num, float min, float max)
{
    float Min = max > min ? min : max;
    float Max = max > min ? max : min;

    float range = fabs(Max -Min);
    if(range == 0) return Min;
    float x = num - Min;                //从0开始卷绕
    x = fmod(x, range);
    if(x < 0.0f) x += range;

    return x + Min;
}




































//------------------------------------------------------------------------------------------------------------
//----------------------------------------------------------------------
//说明 递归均值
//用法 recursive_mean(数据float data, 递归均值句柄Recursive_Mean_Struct* mean_struct_handle);
//返回 true正常 false空句柄
//补充 句柄指向的结构体初始化={0}即可

bool recursive_mean(float data, RecursiveMeanStruct* mean_struct_handle)      
{
    if(mean_struct_handle == NULL)return false;
    RecursiveMeanStruct* handle = mean_struct_handle;

    if(!handle->initialize_flag)
    {
        handle->mean = data;
        handle->count = 1;
        handle->initialize_flag = true;
    }
    else
    {
        handle->count ++;
        handle->mean = handle->mean + (data - handle->mean)/handle->count;
    }
    return true;
}
//------------------------------------------------------------------------------------------------------------







//------------------------------------------------------------------------------------------------------------
//----------------------------------------------------------------------
//Tf取值参考
/*形式1alpha表， 形式2（1-alpha）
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
bool low_pass_filter_1_init(float Tf, LowPassFilter1Struct* filter_data_struct_handle)
{
    if(filter_data_struct_handle == NULL)return false;
    LowPassFilter1Struct* handle = filter_data_struct_handle;
    handle->filter_data = 0;
    handle->Tf = Tf;
    handle->initialize_flag = 1;
    handle->first_calculate_flag = 0;

    return true;
}
//----------------------------------------------------------------------
//说明 一阶低通滤波
//用法 low_pass_filter_1 (数据float data, 时间间隔float deltaT, 一阶低通滤波句柄LowPassFilter1Struct* filter_data_struct_handle);
//返回 true正常 false空句柄/未初始化
bool low_pass_filter_1 (float data, float deltaT, LowPassFilter1Struct* filter_data_struct_handle)
{
    if(filter_data_struct_handle == NULL)return false;
    if(filter_data_struct_handle->initialize_flag == 0)return false;
    
    LowPassFilter1Struct* handle = filter_data_struct_handle;
    
    if(!handle->first_calculate_flag)       //第一次调用直接取data
    {
        handle->first_calculate_flag = true;
        handle ->filter_data = data;
        return true;
    }
    //float alpha = handle->Tf/(handle->Tf + deltaT);
    //handle->filter_data = alpha * handle->filter_data + (1 - alpha) * data;       //形式1
    float alpha = deltaT/(handle->Tf + deltaT);
    handle->filter_data = handle->filter_data + alpha * (data - handle->filter_data);     //形式1
    return true;
}
//------------------------------------------------------------------------------------------------------------







//------------------------------------------------------------------------------------------------------------
//----------------------------------------------------------------------
//说明 一维卡尔曼滤波初始化（只适用于处理单个波动数据）（核心矩阵取1或0）
//用法 kalman_filter_init((float last_P, float Q, float R,一阶低通滤波句柄LowPassFilter1Struct* filter_data_struct_handle);
//返回 true正常 false空句柄
//注意 last_P + R 不为0， 一般0.02f, 0.001f, 0.5f
bool kalman_filter_init(float last_P, float Q, float R, KalmanFilterStruct* filter_data_struct_handle)
{
    if(filter_data_struct_handle == NULL)return false;
    KalmanFilterStruct* handle = filter_data_struct_handle;
    handle->last_P = last_P;
    handle->now_P = 0.0f;
    handle->prediction = 0.0f;
    handle->Kg = 0.0f;
    handle->Q = Q;
    handle->R = R;
    handle->initialize_flag = 1;
    return true;
}
//----------------------------------------------------------------------
//说明 一维卡尔曼滤波（只适用于处理单个波动数据）
//用法 kalman_filter(数据float data, 一维卡尔曼滤波句柄KalmanFilterStruct* filter_data_struct_handle)
//返回 true正常 false除数为0
//注意 先初始化
bool kalman_filter(float data, KalmanFilterStruct* filter_data_struct_handle)
{
    if(filter_data_struct_handle == NULL)return false;
    if(filter_data_struct_handle->initialize_flag == 0)return false;

    KalmanFilterStruct* handle = filter_data_struct_handle;
    
    handle->now_P = handle->last_P + handle->Q;                                         //更新当前协方差
    if(handle->now_P + handle->R == 0)return false;     //防止除0
    handle->Kg = handle->now_P/(handle->now_P + handle->R);                             //计算卡尔曼增益
    handle->prediction = handle->prediction + handle->Kg * (data - handle->prediction); //生成新的预测值（类比一阶低通滤波）
    handle->last_P = (1 - handle->Kg) * handle->now_P;                                  //更新上一次协方差
    return true;
}
//------------------------------------------------------------------------------------------------------------
//说明 完整一阶卡尔曼滤波




//------------------------------------------------------------------------------------------------------------
//说明 PID算法函数

/*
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
    
}PidControl_Handle;
*/ //在.h中已经定义该结构体
void pid_parameter_init(float Kp, float Ki, float Kd, float integral_limit, float derivative_limit, float output_limit, PidControl_Handle* handle_ptr)
{
    handle_ptr->Kp = Kp;
    handle_ptr->Ki = Ki;
    handle_ptr->Kd = Kd;
    handle_ptr->integral_limit = integral_limit;
    handle_ptr->derivative_limit = derivative_limit;
    handle_ptr->output_limit = output_limit;

    handle_ptr->error = 0.0f;
    handle_ptr->last_error = 0.0f;
    handle_ptr->integral = 0.0f;
    handle_ptr->derivative = 0.0f;
    handle_ptr->output = 0.0f;

    handle_ptr->initialize_flag = 1;
}
bool pid_control_calculate(float dt, float error, PidControl_Handle* handle_ptr)
{
    if(handle_ptr->initialize_flag != 1)return false;
    handle_ptr->last_error = handle_ptr->error;
    handle_ptr->error = error;

    handle_ptr->integral += handle_ptr->Ki * handle_ptr->error * dt;
    handle_ptr->derivative = handle_ptr->Kd * (handle_ptr->error - handle_ptr->last_error) / dt;

    

    handle_ptr->integral = constrain_float(handle_ptr->integral, -handle_ptr->integral_limit, handle_ptr->integral_limit);
    handle_ptr->derivative = constrain_float(handle_ptr->derivative, -handle_ptr->derivative_limit, handle_ptr->derivative_limit);


    handle_ptr->output = handle_ptr->Kp * handle_ptr->error + handle_ptr->integral + handle_ptr->derivative;
    handle_ptr->output = constrain_float(handle_ptr->output, -handle_ptr->output_limit, handle_ptr->output_limit);

    return true;
}


//------------------------------------------------------------------------------------------------------------
#include <math.h>
//说明 四元数归一化
Quaternion quaternion_normalize(Quaternion q0)
{
    float norm = sqrtf(q0.w * q0.w + q0.x * q0.x + q0.y * q0.y + q0.z * q0.z);
    if(norm == 0)
    {
        Quaternion v = {1, 0, 0, 0};
        return v;
    }
    Quaternion v;
    v.w = q0.w / norm;
    v.x = q0.x / norm;
    v.y = q0.y / norm;
    v.z = q0.z / norm;
    return v;
}
//说明 四元数计算
//传入单位四元数q 单位向量v0
Quaternion quaternion_conjugate(Quaternion q)
{
    Quaternion v;
    v.w = q.w;
    v.x = -q.x;
    v.y = -q.y;
    v.z = -q.z;
    return v;
}
//四元数乘法运算
Quaternion quaternion_calculate(Quaternion q, Quaternion v0)
{
    Quaternion v;
    v.w = q.w * v0.w - q.x * v0.x - q.y * v0.y - q.z * v0.z;
    v.x = q.w * v0.x + q.x * v0.w + q.y * v0.z - q.z * v0.y;
    v.y = q.w * v0.y + q.y * v0.w - q.x * v0.z + q.z * v0.x;
    v.z = q.w * v0.z + q.z * v0.w + q.x * v0.y - q.y * v0.x;
    v = quaternion_normalize(v);
    return v;
}
//四元数变换 用q
Quaternion quaternion_Transformation(Quaternion q, Quaternion v0)
{
    Quaternion v = quaternion_calculate(quaternion_calculate(q, v0), quaternion_conjugate(q));  //左乘q 右乘q逆
    v = quaternion_normalize(v);
    return v;
}
//四元数变换 用θ rad/s      运算顺序：先qxvqx逆 再qyvqy逆 再qzvqz逆
Quaternion quaternion_Transformation_rad(float theta_x, float theta_y, float theta_z, Quaternion v0)
{
    Quaternion qx = {cos(theta_x/2), sin(theta_x/2), 0, 0};
    Quaternion qy = {cos(theta_y/2), 0, sin(theta_y/2), 0};
    Quaternion qz = {cos(theta_z/2), 0, 0, sin(theta_z/2)};

    Quaternion q = quaternion_calculate(quaternion_calculate(qz, qy), qx);
    Quaternion v = quaternion_Transformation(q, v0);
    return v;

}
#define PI 3.1415926
//四元数变换 用θ °/s        运算顺序：先qxvqx逆 再qyvqy逆 再qzvqz逆
Quaternion quaternion_Transformation_degree(float theta_x, float theta_y, float theta_z, Quaternion v0)
{
    float theta_x_rad = theta_x/ 180 * PI;
    float theta_y_rad = theta_y/ 180 * PI;
    float theta_z_rad = theta_z/ 180 * PI;

    Quaternion qx = {cos(theta_x_rad/2), sin(theta_x_rad/2), 0, 0};
    Quaternion qy = {cos(theta_y_rad/2), 0, sin(theta_y_rad/2), 0};
    Quaternion qz = {cos(theta_z_rad/2), 0, 0, sin(theta_z_rad/2)};

    Quaternion q = quaternion_calculate(quaternion_calculate(qz, qy), qx);
    Quaternion v = quaternion_Transformation(q, v0);
    return v;

}