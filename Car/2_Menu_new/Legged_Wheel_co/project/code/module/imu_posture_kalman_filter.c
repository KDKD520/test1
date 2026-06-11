#include "imu_posture_kalman_filter.h"

//imu结构体声明示例：
imu_struct imu;

//imu结构体初始化
//示例：imu_kalman_filter_init(&imu, 1, 1, 0.002f);//结构体地址，系统噪声协方差，测量噪声协方差，离散时间
void imu_kalman_filter_init(imu_struct * imu, float q, float r, float T)
{
    imu_init();

    imu -> roll = 0;    imu -> pitch = 0;   imu -> yaw = 0; //欧拉角
    imu -> gx = 0;      imu -> gy = 0;      imu -> gz = 0;  //角速度
    imu -> ax = 0;      imu -> ay = 0;      imu -> az = 0;  //加速度
    imu -> mx = 0;      imu -> my = 0;      imu -> mz = 0;  ///磁力

    int i;
    for (i = 0; i < 3;i++)
    {
        imu -> Xk_[i] = 0;//先验估计
        imu -> Xk[i] = 0;//后验估计
        imu -> Uk[i] = 0;//系统输入
        imu -> Zk[i] = 0;//测量状态
        imu -> Pk[i] = 1;//后验估计误差协方差
        imu -> Pk_[i] = 0;//先验估计误差协方差
        imu -> K[i] = 0;//卡尔曼增益
        imu -> Q[i] = q;//系统噪声协方差
        imu -> R[i] = r;//测量噪声协方差
    }

    imu -> T = T;//离散时间
    imu -> resultant_acceleration = 0;
}

//imu卡尔曼融合滤波更新，六轴（陀螺仪加速度计）
//示例：imu_kalman_filter_update(&imu);
void imu_kalman_filter_update(imu_struct * imu, float T)
{
    imu_get_data_last();


    imu -> gx = imu_data.gyro.x.last_data * PI / 180.f;//角速度，单位为 rad/s
    imu -> gy = imu_data.gyro.y.last_data * PI / 180.f;
    imu -> gz = imu_data.gyro.z.last_data * PI / 180.f;
    imu -> ax = imu_data.acc.x.last_data;//加速度，单位为 g(m/s^2)
    imu -> ay = imu_data.acc.y.last_data;
    imu -> az = imu_data.acc.z.last_data;

    if(fabsf(imu -> gx) > MAX_READ_VALUE || fabsf(imu -> gy) > MAX_READ_VALUE || fabsf(imu -> gz) > MAX_READ_VALUE || fabsf(imu -> ax) > MAX_READ_VALUE || fabsf(imu -> ay) > MAX_READ_VALUE || fabsf(imu -> az) > MAX_READ_VALUE)
    {return;}

    imu -> resultant_acceleration = imu -> ax * imu -> ax + imu -> ay * imu -> ay + imu -> az * imu -> az;
    if(imu -> resultant_acceleration > 0)
    {
        imu -> resultant_acceleration = sqrtf(imu -> resultant_acceleration);
    }
    else
    {
        imu -> resultant_acceleration = 0;
        return;
    }

    imu -> Uk[0] = imu -> gx + sin(imu -> Xk[0]) * tan(imu -> Xk[1]) * imu -> gy + cos(imu -> Xk[0]) * tan(imu -> Xk[1]) * imu -> gz;
    imu -> Uk[1] = cos(imu -> Xk[0]) * imu -> gy - sin(imu -> Xk[0]) * imu -> gz;
    imu -> Uk[2] = sin(imu -> Xk[0]) * imu -> gy / cos(imu -> Xk[1]) + cos(imu -> Xk[0]) * imu -> gz / cos(imu -> Xk[1]);
    //step1 - system input

    imu -> Xk_[0] = imu -> Xk[0] + /*imu ->*/ T * imu -> Uk[0];
    imu -> Xk_[1] = imu -> Xk[1] + /*imu ->*/ T * imu -> Uk[1];
    imu -> Xk_[2] = imu -> Xk[2] + /*imu ->*/ T * imu -> Uk[2];
    //step2 - Prior estimation

    imu -> Pk_[0] = imu -> Pk[0] + imu -> Q[0];
    imu -> Pk_[1] = imu -> Pk[1] + imu -> Q[1];
    imu -> Pk_[2] = imu -> Pk[2] + imu -> Q[2];
    //step3 - Prior estimation error covariance

    imu -> K[0] = imu -> Pk_[0] / (imu -> Pk_[0] + imu -> R[0]);
    imu -> K[1] = imu -> Pk_[1] / (imu -> Pk_[1] + imu -> R[1]);
    imu -> K[2] = 0;
    //step4 - kalman gain

    imu -> Zk[0] = atan( imu -> ay / imu -> az );
    imu -> Zk[1] = -atan( imu -> ax / (sqrt( imu -> ay * imu -> ay + imu -> az * imu -> az )));
    imu -> Zk[2] = 0;
    //step5 - measure data

    imu -> Xk[0] = (1 - imu -> K[0]) * imu -> Xk_[0] + imu -> K[0] * imu -> Zk[0];
    imu -> Xk[1] = (1 - imu -> K[1]) * imu -> Xk_[1] + imu -> K[1] * imu -> Zk[1];
    imu -> Xk[2] = imu -> Xk_[2];// + pit_time0_ms * 0.00001052f;
    //step6 - Posterior estimation

    imu -> Pk[0] = (1 - imu -> K[0]) * imu -> Pk_[0];
    imu -> Pk[1] = (1 - imu -> K[1]) * imu -> Pk_[1];
    imu -> Pk[2] = imu -> Pk_[2];
    //step7 - Posterior estimation error covariance

    imu -> roll = imu -> Xk[0] / PI * 180.f;
    imu -> pitch = imu -> Xk[1] / PI * 180.f;
    imu -> yaw = imu -> Xk[2] / PI * 180.f * 1.150; //500us下10圈误差补偿
    //calculate the angle,unit: degree

    // 新增重力补偿计算 ----------------------------------
//    const float GRAVITY = 9.80665f; // 标准重力加速度

    // 从卡尔曼滤波结果中获取当前姿态角（弧度）
    float roll = imu->Xk[0];
    float pitch = imu->Xk[1];

    // 计算三角函数值
    float sin_roll = sinf(roll);
    float cos_roll = cosf(roll);
    float sin_pitch = sinf(pitch);
    float cos_pitch = cosf(pitch);

    // 计算重力在机体坐标系的分量（m/s^2）
    float gx_body = -GRAVITY * sin_pitch;
    float gy_body = GRAVITY * sin_roll * cos_pitch;
    float gz_body = GRAVITY * cos_roll * cos_pitch;

    // 加速度计原始数据转换（g转m/s^2）
    float ax_mps2 = imu->ax;//* GRAVITY;
    float ay_mps2 = imu->ay;//* GRAVITY;
    float az_mps2 = imu->az;//* GRAVITY;

    // 计算线性加速度
    imu->ax_linear = ax_mps2 - gx_body;
    imu->ay_linear = ay_mps2 - gy_body;
    imu->az_linear = az_mps2 - gz_body;
//    printf("%f,%f,%f\n",imu->ax_linear,imu->ay_linear,imu->az_linear);

}

KF_Velocity vel_kf;

// 滤波器初始化
//Q矩阵：反映加速度计的噪声特性，值越大表示对测量值的信任度越低。
//R值：反映磁编码器的测量噪声，值越大表示对预测值的信任度越高。
//初始协方差：根据系统初始不确定性调整，通常设为适度较大的值。
void imu_menc15a_kalman_filter_init(KF_Velocity* kf, float q_pos, float q_vel, float r, float T) {

    kf->Xk_[0] = kf->Xk_[1] = 0;
    kf->Xk[0] = kf->Xk[1] = 0;

    // 初始化协方差矩阵
    kf->Pk[0][0] = 1.0f; kf->Pk[0][1] = 0;
    kf->Pk[1][0] = 0;     kf->Pk[1][1] = 1.0f;

    // 过程噪声矩阵
    kf->Q[0][0] = q_pos; kf->Q[0][1] = 0;
    kf->Q[1][0] = 0;      kf->Q[1][1] = q_vel;

    kf->R = r;
    kf->T = T;

    kf->est_displacement = 0;
    kf->est_velocity = 0;

    kf->original_R = r;
    kf->original_Q[0][0] = q_pos;
    kf->original_Q[1][1] = q_vel;
    kf->direction_factor = 0;
    kf->slip_factor = 0;
    kf->slip_ratio = 0;
}

// 更新步骤（使用磁编码器速度）
void imu_menc15a_kalman_filter_Update(KF_Velocity* kf, float measured_speed, float linear_accel)
{
    // 在重力补偿前增加有效性检查
//    if(fabs(imu.resultant_acceleration) < 0.1f) {
//        // 加速度计数据异常，使用纯轮速估计
//        kf->Xk[1] = measured_speed;
//    }
//    if(/*fabs(linear_accel) > 1.0f && */fabs(measured_speed - kf->Xk_[1]) > 0.2f)
//    {
//        kf->R = kf->original_R * 10000.0f;
//        kf->Q[0][0] = kf->original_Q[0][0] * 10000.0f;
//        kf->Q[1][1] = kf->original_Q[1][1];
//    }

    handle_slip_condition(kf, measured_speed, imu.gz, imu.ax_linear);
// 使用去除重力后的线性加速度进行预测
    const float B[2] = {0.5f * kf->T * kf->T, kf->T};

    // ... 其余协方差预测保持不变 ...
    // 状态转移矩阵A和输入矩阵B
    const float A[2][2] = {{1, kf->T},
                          {0, 1}};
//    // 状态预测
    kf->Xk_[0] = A[0][0]*kf->Xk[0] + A[0][1]*kf->Xk[1] + B[0]*linear_accel;
    kf->Xk_[1] = A[1][0]*kf->Xk[0] + A[1][1]*kf->Xk[1] + B[1]*linear_accel;
//
    // 协方差预测（正确矩阵乘法实现）
    float AP[2][2] = {
        {A[0][0]*kf->Pk[0][0] + A[0][1]*kf->Pk[1][0],
         A[0][0]*kf->Pk[0][1] + A[0][1]*kf->Pk[1][1]},
        {A[1][0]*kf->Pk[0][0] + A[1][1]*kf->Pk[1][0],
         A[1][0]*kf->Pk[0][1] + A[1][1]*kf->Pk[1][1]}
    };

    // 矩阵转置乘法
    kf->Pk_[0][0] = AP[0][0]*A[0][0] + AP[0][1]*A[0][1] + kf->Q[0][0];
    kf->Pk_[0][1] = AP[0][0]*A[1][0] + AP[0][1]*A[1][1] + kf->Q[0][1];
    kf->Pk_[1][0] = AP[1][0]*A[0][0] + AP[1][1]*A[0][1] + kf->Q[1][0];
    kf->Pk_[1][1] = AP[1][0]*A[1][0] + AP[1][1]*A[1][1] + kf->Q[1][1];

    // 计算卡尔曼增益
    const float S = kf->Pk_[1][1] + kf->R;
    kf->K[0] = kf->Pk_[0][1] / S;
    kf->K[1] = kf->Pk_[1][1] / S;

    // 状态更新
    const float y = measured_speed - kf->Xk_[1];
    kf->Xk[0] += kf->K[0] * y;
    kf->Xk[1] += kf->K[1] * y;

    // 更新协方差矩阵
    const float P00 = kf->Pk_[0][0] - kf->K[0] * kf->Pk_[1][0];
    const float P01 = kf->Pk_[0][1] - kf->K[0] * kf->Pk_[1][1];
    const float P11 = kf->Pk_[1][1] - kf->K[1] * kf->Pk_[1][1];

    kf->Pk[0][0] = P00;
    kf->Pk[0][1] = P01;
    kf->Pk[1][0] = kf->Pk_[1][0] - kf->K[1] * kf->Pk_[1][0];
    kf->Pk[1][1] = P11;

    kf->est_displacement += kf->Xk[0];
    kf->est_velocity = kf->Xk[1];

    // 恢复默认R值
    kf->R = kf->original_R;
    kf->Q[0][0] = kf->original_Q[0][0];
    kf->Q[1][1] = kf->original_Q[1][1];

    // 状态约束（防止发散）
    kf->Xk[1] = fmaxf(fminf(kf->Xk[1], MAX_SPEED), -MAX_SPEED);

    //    printf("%f,%f\n",kf->est_displacement,kf->est_velocity);
//    printf("%f,%f,%f,%d\n",Instantaneous_speed,kf->est_velocity,kf->slip_ratio,kf->is_slip);
}