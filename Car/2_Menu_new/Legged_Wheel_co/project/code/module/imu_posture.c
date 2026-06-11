#include "imu_posture.h"


//* imu数据 获取->补偿->滤波->单位换算------------------------------------------------------------------------------

//struct-------------------------------------------------------------------------------------------------------------------------
ImuData imu_data = {0};




//function-------------------------------------------------------------------------------------------------------------------------
//说明 获取三轴角速度、加速度原始值
//注意 要先初始化
static void imu_get_raw(void)
{
    #if IMU_TYPE_USE
    imu660rb_get_acc();
    imu660rb_get_gyro();
    #else
    imu660ra_get_acc();
    imu660ra_get_gyro();
    #endif
    imu_data.acc.x.raw_data = ACC_X_ADJUST;
    imu_data.acc.y.raw_data = ACC_Y_ADJUST;
    imu_data.acc.z.raw_data = ACC_Z_ADJUST;
    
    imu_data.gyro.x.raw_data = GYRO_X_ADJUST;
    imu_data.gyro.y.raw_data = GYRO_Y_ADJUST;
    imu_data.gyro.z.raw_data = GYRO_Z_ADJUST;
}

//说明 初始数据补偿值自计算函数
//注意 如果需要使用，在初始化后将imu静止约0.5s
bool imu_calculate_offset(void)
{
    imu_get_raw();
    float raw_offset_lasttime[3] = {
        imu_data.gyro.x.raw_offset.mean,
        imu_data.gyro.y.raw_offset.mean,
        imu_data.gyro.z.raw_offset.mean
    };
    recursive_mean(imu_data.gyro.x.raw_data, &imu_data.gyro.x.raw_offset);
    recursive_mean(imu_data.gyro.y.raw_data, &imu_data.gyro.y.raw_offset);
    recursive_mean(imu_data.gyro.z.raw_data, &imu_data.gyro.z.raw_offset);
    if((fabs(raw_offset_lasttime[0] - imu_data.gyro.x.raw_offset.mean) >= 5)||(fabs(raw_offset_lasttime[1] - imu_data.gyro.y.raw_offset.mean) >= 5)||(fabs(raw_offset_lasttime[2] - imu_data.gyro.z.raw_offset.mean) >= 5))
    {
        return false;
    }
    return true;
}
//说明 补偿 初始误差补偿后的数据
static void imu_get_offset_compensate(void)
{
    imu_get_raw();
    imu_data.acc.x.offset_compensate = imu_data.acc.x.raw_data - imu_data.acc.x.raw_offset.mean;
    imu_data.acc.y.offset_compensate = imu_data.acc.y.raw_data - imu_data.acc.y.raw_offset.mean;
    imu_data.acc.z.offset_compensate = imu_data.acc.z.raw_data - imu_data.acc.z.raw_offset.mean;
    imu_data.gyro.x.offset_compensate = imu_data.gyro.x.raw_data - imu_data.gyro.x.raw_offset.mean;
    imu_data.gyro.y.offset_compensate = imu_data.gyro.y.raw_data - imu_data.gyro.y.raw_offset.mean;
    imu_data.gyro.z.offset_compensate = imu_data.gyro.z.raw_data - imu_data.gyro.z.raw_offset.mean;
}
//说明 补偿->滤波 获取滤波后的数值
static void imu_get_data_filter(void)
{
    imu_get_offset_compensate();
    #if FILTER_WAY == 1
    kalman_filter(imu_data.acc.x.offset_compensate, &imu_data.acc.x.filter_struct);
    kalman_filter(imu_data.acc.y.offset_compensate, &imu_data.acc.y.filter_struct);
    kalman_filter(imu_data.acc.z.offset_compensate, &imu_data.acc.z.filter_struct);    //一维卡尔曼滤波
    imu_data.acc.x.filter_data = imu_data.acc.x.filter_struct.prediction;
    imu_data.acc.y.filter_data = imu_data.acc.y.filter_struct.prediction;
    imu_data.acc.z.filter_data = imu_data.acc.z.filter_struct.prediction;       //获取滤波值
    kalman_filter(imu_data.gyro.x.offset_compensate, &imu_data.gyro.x.filter_struct);
    kalman_filter(imu_data.gyro.y.offset_compensate, &imu_data.gyro.y.filter_struct);
    kalman_filter(imu_data.gyro.z.offset_compensate, &imu_data.gyro.z.filter_struct);    //一维卡尔曼滤波
    imu_data.gyro.x.filter_data = imu_data.gyro.x.filter_struct.prediction;
    imu_data.gyro.y.filter_data = imu_data.gyro.y.filter_struct.prediction;
    imu_data.gyro.z.filter_data = imu_data.gyro.z.filter_struct.prediction;       //获取滤波值
    #elif FILTER_WAY == 0
    low_pass_filter_1(imu_data.acc.x.offset_compensate, 0.01, &imu_data.acc.x.filter_struct);
    low_pass_filter_1(imu_data.acc.y.offset_compensate, 0.01, &imu_data.acc.y.filter_struct);
    low_pass_filter_1(imu_data.acc.z.offset_compensate, 0.01, &imu_data.acc.z.filter_struct);    //一阶低通滤波
    imu_data.acc.x.filter_data = imu_data.acc.x.filter_struct.filter_data;
    imu_data.acc.y.filter_data = imu_data.acc.y.filter_struct.filter_data;
    imu_data.acc.z.filter_data = imu_data.acc.z.filter_struct.filter_data;       //获取滤波值
    low_pass_filter_1(imu_data.gyro.x.offset_compensate, 0.01, &imu_data.gyro.x.filter_struct);
    low_pass_filter_1(imu_data.gyro.y.offset_compensate, 0.01, &imu_data.gyro.y.filter_struct);
    low_pass_filter_1(imu_data.gyro.z.offset_compensate, 0.01, &imu_data.gyro.z.filter_struct);    //一阶低通滤波
    imu_data.gyro.x.filter_data = imu_data.gyro.x.filter_struct.filter_data;
    imu_data.gyro.y.filter_data = imu_data.gyro.y.filter_struct.filter_data;
    imu_data.gyro.z.filter_data = imu_data.gyro.z.filter_struct.filter_data;       //获取滤波值
    #else
    imu_data.acc.x.filter_data = imu_data.acc.x.offset_compensate;
    imu_data.acc.y.filter_data = imu_data.acc.y.offset_compensate;
    imu_data.acc.z.filter_data = imu_data.acc.z.offset_compensate;     
    imu_data.gyro.x.filter_data = imu_data.gyro.x.offset_compensate;
    imu_data.gyro.y.filter_data = imu_data.gyro.y.offset_compensate;
    imu_data.gyro.z.filter_data = imu_data.gyro.z.offset_compensate;     //获取滤波值
    #endif
}
//说明 获取imu处理完成的数据
void imu_get_data_last(void)
{
    imu_get_data_filter();
    imu_data.acc.x.last_data = imu_data.acc.x.filter_data * imu_transition_factor_acc;
    imu_data.acc.y.last_data = imu_data.acc.y.filter_data * imu_transition_factor_acc;
    imu_data.acc.z.last_data = imu_data.acc.z.filter_data * imu_transition_factor_acc;
    imu_data.gyro.x.last_data = imu_data.gyro.x.filter_data * imu_transition_factor_gyro;
    imu_data.gyro.y.last_data = imu_data.gyro.y.filter_data * imu_transition_factor_gyro;
    imu_data.gyro.z.last_data = imu_data.gyro.z.filter_data * imu_transition_factor_gyro;
}
//说明 imu初始化
void imu_init(void)     
{
    #if IMU_TYPE_USE
    imu660rb_init();
    #else
    imu660ra_init();
    #endif
    #if FILTER_WAY == 1
    kalman_filter_init(0.002f, 0.0001f, 0.05f, &imu_data.acc.x.filter_struct);
    kalman_filter_init(0.002f, 0.0001f, 0.05f, &imu_data.acc.y.filter_struct);
    kalman_filter_init(0.002f, 0.0001f, 0.05f, &imu_data.acc.z.filter_struct);
    kalman_filter_init(0.002f, 0.0001f, 0.05f, &imu_data.gyro.x.filter_struct);
    kalman_filter_init(0.002f, 0.0001f, 0.05f, &imu_data.gyro.y.filter_struct);
    kalman_filter_init(0.002f, 0.0001f, 0.05f, &imu_data.gyro.z.filter_struct);  //初始化一维卡尔曼滤波结构体
    #elif FILTER_WAY == 0
    low_pass_filter_1_init(Tf, &imu_data.acc.x.filter_struct);
    low_pass_filter_1_init(Tf, &imu_data.acc.y.filter_struct);
    low_pass_filter_1_init(Tf, &imu_data.acc.z.filter_struct);
    low_pass_filter_1_init(Tf, &imu_data.gyro.x.filter_struct);
    low_pass_filter_1_init(Tf, &imu_data.gyro.y.filter_struct);
    low_pass_filter_1_init(Tf, &imu_data.gyro.z.filter_struct);      //初始化一阶低通滤波滤波结构体
    #else

    #endif
}

//* 姿态解算---------------------------------------------------------------------------------------------------------------------
//使用imu660ra,用处理后数据进行姿态解算
//俯仰角Pitch   横滚角Poll  偏航角Yaw
//注意 
//  pitch用y轴角速度 x、z轴加速度算
//  poll用x轴角速度 y、z轴加速度转

//include-------------------------------------------------------------------------------------------------------------------------
#include "math.h"
//middle_variable-------------------------------------------------------------------------------------------------------------------------
float gyro_pitch_raw_zero = 0;
float gyro_roll_raw_zero = 0;
float gyro_yaw_raw_zero = 0;
float gyro_pitch_raw = 0;
float gyro_roll_raw = 0;
float gyro_yaw_raw = 0;
int8_t first_calculate_flag = 0;
//struct-------------------------------------------------------------------------------------------------------------------------
EulerAngle_Complement euler_angle_c ={0};
EulerAngle_Quaternions euler_angle_q ={
    .q.w = 1.0f, .q.x = 0.0f, .q.y = 0.0f, .q.z = 0.0f,
    .Kp = 10.0f

};
//function-------------------------------------------------------------------------------------------------------------------------

//说明 计算欧拉角 //>后续转为世界坐标
void imu_calculate_euler_angle_c(void)
{
    imu_get_data_last();
    euler_angle_c.acc_pitch = -atan2(imu_data.acc.y.last_data, -imu_data.acc.z.last_data) / PI *180;
    euler_angle_c.acc_roll = atan2(imu_data.acc.x.last_data, -imu_data.acc.z.last_data) / PI *180;
if(first_calculate_flag != -1)
{
    if(first_calculate_flag >=100)
    {
        first_calculate_flag = -1;
        gyro_pitch_raw_zero = euler_angle_c.acc_pitch;
        gyro_roll_raw_zero = euler_angle_c.acc_roll;
    }
    else first_calculate_flag ++;
}
    gyro_yaw_raw += imu_data.gyro.z.last_data * euler_angle_c.deltaT;
    gyro_pitch_raw += imu_data.gyro.x.last_data * euler_angle_c.deltaT;
    gyro_roll_raw += imu_data.gyro.y.last_data * euler_angle_c.deltaT;
    
    euler_angle_c.gyro_pitch = gyro_pitch_raw_zero + gyro_pitch_raw; //* ACCtoGYRO_factor;
    euler_angle_c.gyro_roll = gyro_roll_raw_zero + gyro_roll_raw; //* ACCtoGYRO_factor;
    euler_angle_c.gyro_yaw = gyro_yaw_raw_zero + gyro_yaw_raw; //* ACCtoGYRO_factor;

    //>互补滤波结果：
    euler_angle_c.pitch = 0.98 * (euler_angle_c.pitch + imu_data.gyro.y.last_data * euler_angle_c.deltaT) + 0.02 * euler_angle_c.acc_pitch;
    euler_angle_c.roll = 0.98 * (euler_angle_c.roll + imu_data.gyro.x.last_data * euler_angle_c.deltaT) + 0.02 * euler_angle_c.acc_roll;
    euler_angle_c.yaw = euler_angle_c.gyro_yaw;
}

//说明 角速度欧拉角和加速度欧拉角匹配系数计算
#define FLASH_SECTION_INDEX     (0)
#define FLASH_PAGE_INDEX        (0)
float ACCtoGYRO_factor = 1;
RecursiveMeanStruct acc_to_gyro_factor;
bool imu_calculate_euler_angle_c_ACCtoGYRO_factor(void)
{
    if(calculate_ACCtoGYRO_factor_success_flag != 1)
    {
        if(fabs(euler_angle_c.acc_pitch - 90) <= 0.1)
        {
            ACCtoGYRO_factor = fabs(euler_angle_c.acc_pitch/gyro_pitch_raw);
            return true;
        }
        else if(fabs(euler_angle_c.acc_roll - 90) <= 0.1)
        {
            ACCtoGYRO_factor = fabs(euler_angle_c.acc_roll/gyro_roll_raw);
            return true;
        }
    }
    return false;
}

//说明 通过四元数法获得欧拉角
void imu_calculate_euler_angle_q(void)
{
    imu_get_data_last();
    Quaternion qx = {cos(imu_data.gyro.x.last_data / 180 * PI * /*ACCtoGYRO_factor **/ euler_angle_q.deltaT / 2), sin(imu_data.gyro.x.last_data / 180 * /*ACCtoGYRO_factor **/ PI * euler_angle_q.deltaT /2), 0, 0};
    Quaternion qy = {cos(imu_data.gyro.y.last_data / 180 * PI * /*ACCtoGYRO_factor **/ euler_angle_q.deltaT / 2), 0, sin(imu_data.gyro.y.last_data / 180 * /*ACCtoGYRO_factor **/ PI * euler_angle_q.deltaT /2), 0};
    Quaternion qz = {cos(imu_data.gyro.z.last_data / 180 * PI * /*ACCtoGYRO_factor **/ euler_angle_q.deltaT / 2), 0, 0, sin(imu_data.gyro.z.last_data / 180 * /*ACCtoGYRO_factor **/ PI * euler_angle_q.deltaT /2)};
    Quaternion q = quaternion_calculate(quaternion_calculate(qz, qx), qy);
    euler_angle_q.q = quaternion_calculate(q, euler_angle_q.q);

    // 四元数转 ZXY 欧拉角
    float roll, pitch, yaw;
    roll = atan2f(2*(euler_angle_q.q.w*euler_angle_q.q.x + euler_angle_q.q.y*euler_angle_q.q.z), 
               1 - 2*(euler_angle_q.q.x*euler_angle_q.q.x + euler_angle_q.q.y*euler_angle_q.q.y));
    pitch = asinf(2*(euler_angle_q.q.w*euler_angle_q.q.y - euler_angle_q.q.z*euler_angle_q.q.x));
    yaw = atan2f(2*(euler_angle_q.q.w*euler_angle_q.q.z + euler_angle_q.q.x*euler_angle_q.q.y), 
              1 - 2*(euler_angle_q.q.y*euler_angle_q.q.y + euler_angle_q.q.z*euler_angle_q.q.z));
    // 弧度转角度
    euler_angle_q.roll  = roll  * 180.0f / PI;
    euler_angle_q.pitch = pitch * 180.0f / PI;
    euler_angle_q.yaw   = yaw   * 180.0f / PI;
}
