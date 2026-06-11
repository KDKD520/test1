#include "balance_test.h"
#include "task/schedule.h"
#include "part_task/mcu_uart_task.h"


int16_t duty_1 = 0;
int16_t duty_2 = 0;
float uq_1 =0;
float uq_2 =0;
int16_t duty_output_1 = 0;
int16_t duty_output_2 = 0;
BalanceControlStruct debug_struct_pid = {
    0, 0.8, 0, 8.0,
    .idle_speed_limit_factor = 1.0f
};//>初始参数，后续通过串口调试修改







void vPartTask_balance_control_init(void)//已经在其他地方初始化，后续修改
{
    small_driver_uart_init();
}







Channel_to_one ch;
void remote_to_control(void)
{
    ch.target_pitch_channel = ((float)uart_receiver.channel[1] - 840.0f) / 1680.0f;
    ch.target_gz_channel = ((float)uart_receiver.channel[0] - 848.0f) / 1680.0f;
    ch.get_point_channel = ((float)uart_receiver.channel[5] - 192.0f) / 1600.0f;
    ch.start_or_stop_get_point_channel = ((float)uart_receiver.channel[3] - 192.0f) / 1600.0f;
    ch.clear = ((float)uart_receiver.channel[4] - 192.0f) / 1600.0f;
    ch.romote_turn = ((float)uart_receiver.channel[2] - 192.0f) / 1600.0f;
} 

//目标速度输入大约+-0.2，不然会倒
//目标gz一样
void balance_control_hold2_up_lqr_remote(float target_speed_norm, float target_gz_norm, float target_pitch_norm)
{
    target_speed_norm = constrain_float(target_speed_norm, -1.0f, 1.0f);
    target_gz_norm = constrain_float(target_gz_norm, -1.0f, 1.0f);
    target_pitch_norm = constrain_float(target_pitch_norm, -1.0f, 1.0f);
    //转速换算 rpm->m/s
    float current_speed_angle_1 = -motor_value.receive_left_speed_data;
    float current_speed_angle_2 = motor_value.receive_right_speed_data;
    debug_struct_pid.current_speed1 = current_speed_angle_1 * 0.0042;
    debug_struct_pid.current_speed2 = current_speed_angle_2 * 0.0042;

    //输出
    duty_1 = (int16_t)(debug_struct_pid.K_pitch * (debug_struct_pid.target_pitch1 + debug_struct_pid.zero_pitch - imu.pitch) - debug_struct_pid.K_pitch_gyro * (0 - imu.gy) + debug_struct_pid.K_speed * (debug_struct_pid.target_speed - debug_struct_pid.current_speed1) + debug_struct_pid.K_turn * (debug_struct_pid.target_gz - imu.gz) + constrain_float(debug_struct_pid.K_posture * (debug_struct_pid.target_posture- debug_struct_pid.posture), -5000, 5000) );//+ debug_struct_pid.bias_value);//10ms一次
    duty_2 = (int16_t)(debug_struct_pid.K_pitch * (debug_struct_pid.target_pitch1 + debug_struct_pid.zero_pitch - imu.pitch) - debug_struct_pid.K_pitch_gyro * (0 - imu.gy) + debug_struct_pid.K_speed * (debug_struct_pid.target_speed - debug_struct_pid.current_speed2) - debug_struct_pid.K_turn * (debug_struct_pid.target_gz - imu.gz) + constrain_float(debug_struct_pid.K_posture * (debug_struct_pid.target_posture- debug_struct_pid.posture), -5000, 5000) );//+ debug_struct_pid.bias_value);//10ms一次
    
    //加入遥控器ch2控制前后
    //float ch2 = ((float)uart_receiver.channel[1] - 840.0f) / 1680.0f;   //>遥控器通道归一化-1~1(最大灵敏度时)
    float delta_posture = (debug_struct_pid.current_speed1 + debug_struct_pid.current_speed2) * 0.001f / 2.0;
    if(fabsf(target_pitch_norm) > 0.01f)
    {
        debug_struct_pid.target_pitch1 = target_pitch_norm * 5.0f; //>目标倾角: 归一化后乘以10得到实际目标倾角，后续根据测试调整
    }
    if(fabsf(target_speed_norm) > 0.01f) //>死区
    {
        debug_struct_pid.target_posture += delta_posture; //>有输入时锁定姿态，防止姿态被速度环拉偏
        //目标倾角: debug_struct_pid.target_pitch1 = (target_pitch_norm * 10);
        debug_struct_pid.target_speed = target_speed_norm *1.5;
    }
    debug_struct_pid.posture += delta_posture;
    if (fabsf(target_gz_norm) > 0.02f)
    {
        debug_struct_pid.target_gz = target_gz_norm * 3.75; 
    }
    else
    {
        debug_struct_pid.target_gz = 0;
    }
    
  
    if(duty_1 > 0 ) uq_1 = (duty_1 + debug_struct_pid.zero_duty) * 12.2f / 10000.0f;
    else uq_1 = (duty_1 - debug_struct_pid.zero_duty) * 12.2f / 10000.0f;
    if(duty_2 > 0 ) uq_2 = (duty_2 + debug_struct_pid.zero_duty) * 12.2f / 10000.0f;
    else uq_2 = (duty_2 - debug_struct_pid.zero_duty) * 12.2f / 10000.0f;
    //>加入zero_duty是为了克服电机死区，后续通过调试修改
    if(motor_bus_voltage < 11.0f || motor_bus_voltage > 12.6f) motor_bus_voltage = 12.0f;
    duty_output_1 = (int16_t)(uq_1 / motor_bus_voltage * 10000);
    duty_output_2 = (int16_t)(uq_2 / motor_bus_voltage * 10000);


    //>空载速度保护 暂时保护
    float absolute_speed_average = (fabs(debug_struct_pid.current_speed1) + fabs(debug_struct_pid.current_speed2))/2;
    
    if(absolute_speed_average > 0.63f)
    {
        //速度大于150rpm时，开始衰减速度输出，即基础系数为1，最小为0.1
        //>测试阶段防失控，后续稳定后放开上线或改为以空载判断为基础的衰减

        //!这里单位统一用m/s
        debug_struct_pid.idle_speed_limit_factor = 1.0f / (1.0f + 8.57f * constrain_float(absolute_speed_average - 1.05f, 0.0f, 1.05f) );//速度达到400rmpm/ 1.05m/s时达到最大衰减
        debug_struct_pid.idle_speed_limit_factor = constrain_float(debug_struct_pid.idle_speed_limit_factor, 0.1, 1);

        duty_output_1 = (int16_t)(debug_struct_pid.idle_speed_limit_factor * duty_output_1);
        duty_output_2 = (int16_t)(debug_struct_pid.idle_speed_limit_factor * duty_output_2);
 
    }
    
    //输出限幅
    duty_output_1 = constrain_in16_t(duty_output_1, -9990, 9990);
    duty_output_2 = constrain_in16_t(duty_output_2, -9990, 9990);


    if(imu.pitch - debug_struct_pid.zero_pitch >= 32.0f || imu.pitch - debug_struct_pid.zero_pitch <= -32.0f) //保护
    {
        duty_output_1 = 0;
        duty_output_2 = 0;
    }
    small_driver_set_duty(-duty_output_1, duty_output_2);
}
//*方向说明：右手定则 四指沿电机旋转方向，拇指指向磁编码器


uint32_t Tim_last = 0;
void balance_control_hold2_up_lqr_remote_P(float target_speed_norm, float target_gz_norm, float target_pitch_norm)
{
    target_speed_norm = constrain_float(target_speed_norm, -1.0f, 1.0f);
    target_gz_norm = constrain_float(target_gz_norm, -1.0f, 1.0f);
    target_pitch_norm = constrain_float(target_pitch_norm, -1.0f, 1.0f);
    //转速换算 rpm->m/s
    float current_speed_angle_1 = -motor_value.receive_left_speed_data;
    float current_speed_angle_2 = motor_value.receive_right_speed_data;
    debug_struct_pid.current_speed1 = current_speed_angle_1 * 0.0042;
    debug_struct_pid.current_speed2 = current_speed_angle_2 * 0.0042;

    //输出
    duty_1 = (int16_t)(debug_struct_pid.K_pitch * (debug_struct_pid.target_pitch1 + debug_struct_pid.zero_pitch - imu.pitch) - debug_struct_pid.K_pitch_gyro * (0 - imu.gy) + debug_struct_pid.K_speed * (debug_struct_pid.target_speed - debug_struct_pid.current_speed1) + debug_struct_pid.K_turn * (debug_struct_pid.target_gz - imu.gz) + constrain_float(debug_struct_pid.K_posture * (debug_struct_pid.target_posture- debug_struct_pid.posture), -5000, 5000) );//+ debug_struct_pid.bias_value);//10ms一次
    duty_2 = (int16_t)(debug_struct_pid.K_pitch * (debug_struct_pid.target_pitch1 + debug_struct_pid.zero_pitch - imu.pitch) - debug_struct_pid.K_pitch_gyro * (0 - imu.gy) + debug_struct_pid.K_speed * (debug_struct_pid.target_speed - debug_struct_pid.current_speed2) - debug_struct_pid.K_turn * (debug_struct_pid.target_gz - imu.gz) + constrain_float(debug_struct_pid.K_posture * (debug_struct_pid.target_posture- debug_struct_pid.posture), -5000, 5000) );//+ debug_struct_pid.bias_value);//10ms一次
    
    //加入遥控器ch2控制前后
    //float ch2 = ((float)uart_receiver.channel[1] - 840.0f) / 1680.0f;   //>遥控器通道归一化-1~1(最大灵敏度时)
    float delta_posture = (debug_struct_pid.current_speed1 + debug_struct_pid.current_speed2) * 0.001f / 2.0;
    if(fabsf(target_pitch_norm) > 0.01f)
    {
        debug_struct_pid.target_pitch1 = target_pitch_norm * 6.0f; //>目标倾角: 归一化后乘以10得到实际目标倾角，后续根据测试调整
    }
    uint32_t Time = timer_get(TC_TIME2_CH0);
    uint32_t delta_time = Time - Tim_last;
    Tim_last = Time;
    if(fabsf(target_speed_norm) > 0.01f) //>死区
    {
        

        debug_struct_pid.target_posture += target_speed_norm * delta_time * 1e-6;//delta_posture; //>有输入时锁定姿态，防止姿态被速度环拉偏
        //目标倾角: debug_struct_pid.target_pitch1 = (target_pitch_norm * 10);
        debug_struct_pid.target_speed = 0.0f;//target_speed_norm *2.0;
    }
    debug_struct_pid.posture += delta_posture;
    if (fabsf(target_gz_norm) > 0.02f)
    {
        debug_struct_pid.target_gz = target_gz_norm * 3.75; 
    }
    else
    {
        debug_struct_pid.target_gz = 0;
    }
    
  
    if(duty_1 > 0 ) uq_1 = (duty_1 + debug_struct_pid.zero_duty) * 12.2f / 10000.0f;
    else uq_1 = (duty_1 - debug_struct_pid.zero_duty) * 12.2f / 10000.0f;
    if(duty_2 > 0 ) uq_2 = (duty_2 + debug_struct_pid.zero_duty) * 12.2f / 10000.0f;
    else uq_2 = (duty_2 - debug_struct_pid.zero_duty) * 12.2f / 10000.0f;
    //>加入zero_duty是为了克服电机死区，后续通过调试修改
    if(motor_bus_voltage < 11.0f || motor_bus_voltage > 12.6f) motor_bus_voltage = 12.0f;
    duty_output_1 = (int16_t)(uq_1 / motor_bus_voltage * 10000);
    duty_output_2 = (int16_t)(uq_2 / motor_bus_voltage * 10000);


    //>空载速度保护 暂时保护
    float absolute_speed_average = (fabs(debug_struct_pid.current_speed1) + fabs(debug_struct_pid.current_speed2))/2;
    
    if(absolute_speed_average > 0.63f)
    {
        //速度大于150rpm时，开始衰减速度输出，即基础系数为1，最小为0.1
        //>测试阶段防失控，后续稳定后放开上线或改为以空载判断为基础的衰减

        //!这里单位统一用m/s
        debug_struct_pid.idle_speed_limit_factor = 1.0f / (1.0f + 8.57f * constrain_float(absolute_speed_average - 1.05f, 0.0f, 1.05f) );//速度达到400rmpm/ 1.05m/s时达到最大衰减
        debug_struct_pid.idle_speed_limit_factor = constrain_float(debug_struct_pid.idle_speed_limit_factor, 0.1, 1);

        duty_output_1 = (int16_t)(debug_struct_pid.idle_speed_limit_factor * duty_output_1);
        duty_output_2 = (int16_t)(debug_struct_pid.idle_speed_limit_factor * duty_output_2);
 
    }
    
    //输出限幅
    duty_output_1 = constrain_in16_t(duty_output_1, -9990, 9990);
    duty_output_2 = constrain_in16_t(duty_output_2, -9990, 9990);


    if(imu.pitch - debug_struct_pid.zero_pitch >= 32.0f || imu.pitch - debug_struct_pid.zero_pitch <= -32.0f) //保护
    {
        duty_output_1 = 0;
        duty_output_2 = 0;
    }
    small_driver_set_duty(-duty_output_1, duty_output_2);
}
//*方向说明：右手定则 四指沿电机旋转方向，拇指指向磁编码器




static void balance_control_hold2_up_lqr_point(float target_pitch, float target_gz)
{
    //转速换算 rpm->m/s
    float current_speed_angle_1 = -motor_value.receive_left_speed_data;
    float current_speed_angle_2 = motor_value.receive_right_speed_data;
    debug_struct_pid.current_speed1 = current_speed_angle_1 * 0.0042;
    debug_struct_pid.current_speed2 = current_speed_angle_2 * 0.0042;


    if(fabsf(target_pitch) > 0.25f) //>死区
    {
        debug_struct_pid.target_posture = debug_struct_pid.posture ; //>有输入时锁定姿态，防止姿态被速度环拉偏
    }
    else if(fabsf(target_pitch) <= 0.25f)
    {
        target_pitch = 0;
    }

    if (fabsf(target_gz) <= 0.01f)
    {
        target_gz = 0;
    }

    //输出
    duty_1 = (int16_t)(debug_struct_pid.K_pitch * (target_pitch + debug_struct_pid.zero_pitch - imu.pitch) - debug_struct_pid.K_pitch_gyro * (0 - imu.gy) + debug_struct_pid.K_speed * (0 - debug_struct_pid.current_speed1) + debug_struct_pid.K_turn * (target_gz - imu.gz) + constrain_float(debug_struct_pid.K_posture * (debug_struct_pid.target_posture- debug_struct_pid.posture), -5000, 5000) );//+ debug_struct_pid.bias_value);//10ms一次
    duty_2 = (int16_t)(debug_struct_pid.K_pitch * (target_pitch + debug_struct_pid.zero_pitch - imu.pitch) - debug_struct_pid.K_pitch_gyro * (0 - imu.gy) + debug_struct_pid.K_speed * (0 - debug_struct_pid.current_speed2) - debug_struct_pid.K_turn * (target_gz - imu.gz) + constrain_float(debug_struct_pid.K_posture * (debug_struct_pid.target_posture- debug_struct_pid.posture), -5000, 5000) );//+ debug_struct_pid.bias_value);//10ms一次
    

    
  
    if(duty_1 > 0 ) uq_1 = (duty_1 + debug_struct_pid.zero_duty) * 12.2f / 10000.0f;
    else uq_1 = (duty_1 - debug_struct_pid.zero_duty) * 12.2f / 10000.0f;
    if(duty_2 > 0 ) uq_2 = (duty_2 + debug_struct_pid.zero_duty) * 12.2f / 10000.0f;
    else uq_2 = (duty_2 - debug_struct_pid.zero_duty) * 12.2f / 10000.0f;
    //>加入zero_duty是为了克服电机死区，后续通过调试修改
    if(motor_bus_voltage < 11.0f || motor_bus_voltage > 12.6f) motor_bus_voltage = 12.0f;
    duty_output_1 = (int16_t)(uq_1 / motor_bus_voltage * 10000);
    duty_output_2 = (int16_t)(uq_2 / motor_bus_voltage * 10000);


    //>空载速度保护 暂时保护
    float absolute_speed_average = (fabs(debug_struct_pid.current_speed1) + fabs(debug_struct_pid.current_speed2))/2;
    debug_struct_pid.posture += (debug_struct_pid.current_speed1 + debug_struct_pid.current_speed2) * 0.001f / 2.0;
    if(absolute_speed_average > 0.63f)
    {
        //速度大于150rpm时，开始衰减速度输出，即基础系数为1，最小为0.1
        //>测试阶段防失控，后续稳定后放开上线或改为以空载判断为基础的衰减

        //!这里单位统一用m/s
        debug_struct_pid.idle_speed_limit_factor = 1.0f / (1.0f + 8.57f * constrain_float(absolute_speed_average - 1.05f, 0.0f, 1.05f) );//速度达到400rmpm/ 1.05m/s时达到最大衰减
        debug_struct_pid.idle_speed_limit_factor = constrain_float(debug_struct_pid.idle_speed_limit_factor, 0.1, 1);

        duty_output_1 = (int16_t)(debug_struct_pid.idle_speed_limit_factor * duty_output_1);
        duty_output_2 = (int16_t)(debug_struct_pid.idle_speed_limit_factor * duty_output_2);
 
    }
    
    //输出限幅
    duty_output_1 = constrain_in16_t(duty_output_1, -9990, 9990);
    duty_output_2 = constrain_in16_t(duty_output_2, -9990, 9990);


    if(imu.pitch - debug_struct_pid.zero_pitch >= 32.0f || imu.pitch - debug_struct_pid.zero_pitch <= -32.0f) //保护
    {
        duty_output_1 = 0;
        duty_output_2 = 0;
    }
    small_driver_set_duty(-duty_output_1, duty_output_2);
}



PidControl_Handle target_speed_pid_struct =
{
    .initialize_flag = 1,
    .derivative_limit = 0,      //不微分
    .integral_limit = 0.1,
    
    .Kp = 0.15,
    .Ki = 0.03,
    .Kd = 0,        //不使用D
    
    .output_limit = 1,
};
uint8_t divid_get_speed = 0;
uint8_t divid_get_voltage = 0;
char buf_wireless[64];
void vPartTask_balance_control(void)
{
if(balance_pit_flag == 1)
{
    balance_pit_flag = 0;
    remote_to_control();
    if(0 == remote_mode) balance_control_hold2_up_lqr_remote(0.0f, 0.0f, 0.0f);        //主要进行调平衡参数
    else if(2 == remote_mode) 
    {
        if(1 == remote_disconnection_flag)
        {
            balance_control_hold2_up_lqr_remote(ch.target_pitch_channel, ch.target_gz_channel, 0.0f);
        }
        else
        {
            balance_stop();
        }
    }
    else if(1 == remote_mode) 
    {

        ins_go_to_destination_update();

        
        //float mean_speed = (debug_struct_pid.current_speed1 + debug_struct_pid.current_speed2)/2;
        //float target_pitch = 0.0f;
        //pid_control_calculate(0.001, target_pitch - mean_speed, &target_speed_pid_struct);
        //target_pitch =  target_speed_pid_struct.output;

        //#if WIRELESS_NODE
        //snprintf(buf_wireless, sizeof(buf_wireless), "%d,%d\r\n", (int16_t)(target_pitch * 10000), (int16_t)(mean_speed * 10000));
        //wireless_uart_send_buffer((uint8_t*)buf_wireless, strlen(buf_wireless));
        //#endif

        float target_gz = coordinate.target_coordinate_state.target_gz / 0.45 * 0.1;
        float target_pitch = coordinate.target_coordinate_state.target_pitch /3 * 0.1;

        balance_control_hold2_up_lqr_remote(target_pitch, target_gz, 0.0f);
        //balance_control_hold2_up_lqr_point(coordinate.target_coordinate_state.target_pitch, coordinate.target_coordinate_state.target_gz);

    }
    



    divid_get_speed ++;
    if(divid_get_speed >= 100)
    {
        divid_get_speed = 0;
        small_driver_get_speed();

        divid_get_voltage ++;
        if(divid_get_voltage >= 100)
        {
            divid_get_voltage = 0;
        }
    }
    
    if(divid_get_voltage == 0)
    {
        small_driver_get_voltage();
    }
}
}

void balance_control(void)
{
    //current_speed = (motor_value.receive_left_speed_data + motor_value.receive_right_speed_data) / 2.0f;
    //output_left = K_pitch * (target_pitch - pitch);
    //target_pitch = K2 *(target_speed – current_speed);
    //motor_output_set(&motor_struct_left, output_torque);

}


//float zero_pitch_static = 8.4f;
void balance_param_first_set(void)
{
    debug_struct_pid.K_pitch = 535;//410;//350;
    debug_struct_pid.K_speed = 7500;//6560;
    debug_struct_pid.K_pitch_gyro = 3000;//3660;
    debug_struct_pid.K_turn = -4100;

    debug_struct_pid.zero_duty = 180;

    debug_struct_pid.posture = 0;
    debug_struct_pid.K_posture = 19000;
    debug_struct_pid.zero_pitch = 10.0;
}

uint8_t flag = 0;
void balance_stop(void)
{
        memset(&debug_struct_pid, 0, sizeof(debug_struct_pid));
        debug_struct_pid.idle_speed_limit_factor = 1.0f;
        small_driver_set_duty(0, 0);
}

void balance_param_set_and_pitch_zero(void)
{
    debug_struct_pid.K_pitch = 780;//380;
    debug_struct_pid.K_speed = 6500;//5560;
    debug_struct_pid.K_pitch_gyro = 3300;//2800;//2560;
    debug_struct_pid.K_turn = -4000;//-3600;

    debug_struct_pid.zero_duty = 70;

    debug_struct_pid.posture = 0;
    debug_struct_pid.K_posture = 18000;//3500;
    debug_struct_pid.zero_pitch = imu.pitch;
}

//PIDWHL,535,7500,3000,13,180,-4100,19000,0.0  12.2
//对应的 duty是12.2下的duty/10000
//故duty变电压 12.2*duty/10000




void balance_param_harsh_but_unstick_set(void)
{
    debug_struct_pid.K_pitch = 780;//410;//350;
    debug_struct_pid.K_speed = 6500;//6560;
    debug_struct_pid.K_pitch_gyro = 3300; //2800;//3660;
    debug_struct_pid.K_turn = -4000;

    debug_struct_pid.zero_duty = 70;

    debug_struct_pid.posture = 0;
    debug_struct_pid.K_posture = 18000;//3500
    debug_struct_pid.zero_pitch = 5.0;
}


//PIDWHL,680,8100,3100,13,180,-4100,31000,0.0  抗扰动增强，但是耗电+易堵转


void balance_param_set(void)
{
    //balance_param_first_set();
    balance_param_harsh_but_unstick_set();
}

//! PIDWHL,650,7500,3000,10,100,-4000,15200,0.0
//! PIDWHL,650,8100,3200,10,100,-4000,15200,0.0
//12.6-12.3
//12.2
//!PIDWHL,680,7800,3000,10,100,-4000,15200,0.0



//*最新处理（Kgz小）
//12.6-12.2
//! PIDWHL,750,6000,2500,12,100,-4000,17200,0.0
//12.25-
//! PIDWHL,770,6300,2600,12,100,-4000,18200,0.0




//?PIDWHL,770,6500,2600,5,20,-4000,3500,0.0
//?PIDWHL,780,6500,2600,5,70,-4000,3500,0.0