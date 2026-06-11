#include "tasks.h"






//自转两圈
//angle角度 单位°，两圈720
Self_Rotation_Struct remote_rotation_struct;
Self_Rotation_Struct point_rotation_struct;
LowPassFilter1Struct target_angel_struct =
{
    .initialize_flag = 1,
    .Tf = 0.001f,
};

uint16_t counter1 = 0;
uint16_t counter2 = 0;
static State_Return_enum self_rotation(float angle, Self_Rotation_Struct* handle)
{
    handle->yaw_sum += (imu.gz * imu.deltaT * 1e-6) * 180 / PI;
    if(handle->yaw_sum >= angle)
    {
        low_pass_filter_1(-0.20, 0.01, &target_angel_struct);
        float tgz = target_angel_struct.filter_data;
        balance_control_hold2_up_lqr_remote(0, tgz, 0.0f);
        
        return TASK_RUNNING;
    }
    else if(handle->yaw_sum < angle)
    {
        //handle->yaw_sum = 0.0f;

        target_angel_struct.filter_data = 0.0f;
        target_angel_struct.first_calculate_flag = 0;
        return TASK_FINISH;
    }
    return TASK_RUNNING;
}












//-------------------------------------------------------------------------------------------------------------------


//init
void vTask_init(void)
{
    vPartTask_Imu_Init();
    vPartTask_show_init();
    
    servo_init_all();                       // 初始化 4 个舵机，输出中位

    vPartTask_mcu_debug_init();
    small_driver_uart_init_self();


    remote_to_control();
    get_point_channel_last = ch.get_point_channel;
    ch_clear_last = ch.clear;
    romote_turn_last = ch.romote_turn;
}




void show_state()
{
    if(0 == remote_mode) ips200_show_string(10*8 + 2*8, 1*16, "BANLANCE");

    else if(1 == remote_mode) 
    {
        ips200_show_string(10*8 + 2*8, 1*16, "POINT");
        if(Point_State == P_TASK_ROTATION) ips200_show_string(10*8 + 2*8, 2*16, "ROTATION");
        else if(Point_State == P_IDLE) ips200_show_string(10*8 + 2*8, 2*16, "IDLE");
    }

    else if(2 == remote_mode) 
    {
        ips200_show_string(10*8 + 2*8, 1*16, "REMOTE");
        if(Remote_State == R_TASK_ROTATION) ips200_show_string(10*8 + 2*8, 2*16, "ROTATION");
        else if(Remote_State == R_IDLE) ips200_show_string(10*8 + 2*8, 2*16, "IDLE");
    }
}

void begin_point_road(void)
{
    remote_mode = 1;
    State = POINT;
    Point_State = P_IDLE;
    ins_go_to_destination_flag = 0;
    coordinate.target_coordinate_state.target_coordinate_index = 0;
    coordinate.coordinate_state.current_x = 0.0f;
    coordinate.coordinate_state.current_y = 0.0f;

}
void begin_point_road_2(void)
{
    remote_mode = 1;
    State = POINT;
    Point_State = P_RODE;
    ins_go_to_destination_flag = 0;
    coordinate.target_coordinate_state.target_coordinate_index = 0;
    coordinate.coordinate_state.current_x = 0.0f;
    coordinate.coordinate_state.current_y = 0.0f;

}
char buf_wireless1[64];
uint8_t divid_get_speed_1 = 0;
uint8_t divid_get_voltage_1 = 0;
float romote_turn_last;
float target_gz_1;
float target_pitch_1;
uint32_t T_last = 0;
uint32_t Tim_1 = 0;
uint32_t deltaT_1 = 0;
void vTask_run(void)
{
    vPartTask_Imu_Posture_Resolve();
    remote_to_control();
    //vPartTask_balance_control();
    //get_point();
    show_state();
    if(balance_pit_flag == 1)   //平衡控制状态机
    {
        servo_update();                     // 舵机斜坡更新 + PWM 输出（每次调用自动计算 dt）
    
    //根据按钮更新主状态：
    if(0 == remote_mode) State = BANLANCE;
    else if(1 == remote_mode) State = POINT;
    else if(2 == remote_mode) State = REMOTE;
    divid_get_speed_1 ++;
    if(divid_get_speed_1 >= 100)
    {
        divid_get_speed_1 = 0;
        small_driver_get_speed();

        
        #if WIRELESS_NODE
        //float mean_speed = (debug_struct_pid.current_speed1 + debug_struct_pid.current_speed2)/2;
        //snprintf(buf_wireless1, sizeof(buf_wireless1), "%d, %d, %d, %d, %d, %d, %d, %d\r\n", 0, (int16_t)(imu.pitch*10000), 0, (int16_t)(mean_speed*10000), 0, (int16_t)(imu.gz*10000), 0, (int16_t)(debug_struct_pid.posture*10000));
        //wireless_uart_send_buffer((uint8_t*)buf_wireless1, strlen(buf_wireless1));
        #endif



        divid_get_voltage_1 ++;
        if(divid_get_voltage_1 >= 100)
        {
            divid_get_voltage_1 = 0;
        }
    }
    if(divid_get_voltage_1 == 0)
    {
        small_driver_get_voltage();
    }

    switch(State)
    {
        
        case STOP:
            break;


        case BANLANCE:
            get_point();    //在该状态下，遥控器可采点，但无法控制   用于采点测试
            balance_control_hold2_up_lqr_remote(0.0f, 0.0f, 0.0f);
            break;


        case POINT://目前写科目2部分
            get_point();    //在该状态下，遥控器可采点，但无法控制   用于采点测试
            switch(Point_State) // 直接科目二
            {
                case P_IDLE:    
                    target_pitch_1 = 0.0f;
                    target_gz_1 = 0.0f;         //先保持平衡，后续改为根据坐标调整
                    if(ins_go_to_destination_flag == 0)
                    {
                        if(ins_go_to_destination_update() == TASK_FINISH) Point_State = P_TASK_ROTATION;//Point_State = P_TASK_ROTATION; 
                        else
                        {
                            target_gz_1 = coordinate.target_coordinate_state.target_gz / 0.45 * 0.14;
                            target_pitch_1 = coordinate.target_coordinate_state.target_pitch /2 * 0.10;
                            balance_control_hold2_up_lqr_remote_P(target_pitch_1, target_gz_1, target_pitch_1*1.0f); 
                        }
                    }
                    else
                    {
                        balance_control_hold2_up_lqr_remote(target_pitch_1, target_gz_1, 0.0f);
                    }
                    


                    break;
                case P_TASK_ROTATION:
                    target_pitch_1 = 0.0f;
                    target_gz_1 = 0.0f; 
                    counter1 ++;
                    if(counter1 < 1000)  
                    {
                        balance_control_hold2_up_lqr_remote_P(target_pitch_1, target_gz_1, target_pitch_1*1.0f);
                    }
                    else
                    {
                        low_pass_filter_1(-0.20, 0.01, &target_angel_struct);
                        float tgz = target_angel_struct.filter_data;
                        
                        if(point_rotation_struct.yaw_sum < -720) 
                        {
                            
                            Point_State = P_IDLE;
                            
                            counter1 = 0;
                            counter2 = 0;
                            target_angel_struct.filter_data = 0.0f;
                            point_rotation_struct.yaw_sum = 0.0f;

                        }
                        
                        balance_control_hold2_up_lqr_remote_P(0, tgz, 0.0f);
                        point_rotation_struct.yaw_sum += (imu.gz * deltaT_1 * 1e-6) * 180 / PI / 600.0f * 720.0f;
                    }
                    Tim_1 = timer_get(TC_TIME2_CH0);
                    deltaT_1 = Tim_1 - T_last;
                    T_last = Tim_1;
                    //Tim_1 = timer_get(TC_TIME2_CH0);
                    //deltaT_1 = Tim_1 - T_last;
                    //T_last = Tim_1;
                    //low_pass_filter_1(-0.2, 0.01, &target_angel_struct);
                    //float tgz = target_angel_struct.filter_data;
                    //balance_control_hold2_up_lqr_remote(0, tgz, 0.0f);
                    //point_rotation_struct.yaw_sum += (imu.gz * deltaT_1 * 1e-6) * 180 / PI / 600.0f * 720.0f;
                    //if(point_rotation_struct.yaw_sum < -720) 
                    //{
                        //counter1 ++; 
                        //balance_control_hold2_up_lqr_remote(0.0f, 0.0f, 0.0f);
                        //if(counter1 > 500)
                        //{
                            //counter1 = 0;
                            //point_rotation_struct.yaw_sum = 0.0f;       //写在这里，不然死循环
                            //Point_State = P_IDLE;
                            
                        //}
                    //}
               
                    //if(TASK_FINISH == self_rotation(-720, &point_rotation_struct))      //判断zhong
                    //{
                        //counter1 ++; 
                        //balance_control_hold2_up_lqr_remote(0.0f, 0.0f, 0.0f);
                        //if(counter1 > 500)
                        //{
                        //    point_rotation_struct.yaw_sum = 0.0f;       //写在这里，不然死循环
                        //    Point_State = P_IDLE;
                            
                        //}
                        

                        
                    //}
                    break;
                case P_RODE:
                    target_pitch_1 = 0.0f;
                    target_gz_1 = 0.0f;         //先保持平衡，后续改为根据坐标调整
                    if(ins_go_to_destination_flag == 0)
                    {
                        if(ins_go_to_destination_update_rode() == TASK_FINISH) Point_State = P_RODE;//Point_State = P_TASK_ROTATION; 
                        else
                        {
                            target_gz_1 = coordinate.target_coordinate_state.target_gz / 0.45 * 0.14;
                            target_pitch_1 = coordinate.target_coordinate_state.target_pitch /2 * 0.10;
                            balance_control_hold2_up_lqr_remote_P(target_pitch_1, target_gz_1, target_pitch_1*1.0f); 
                        }
                    }
                    else
                    {
                        balance_control_hold2_up_lqr_remote(target_pitch_1, target_gz_1, 0.0f);
                    }
                    break;

            }
            break;


        case REMOTE:
            get_point();        //可采点
            if(ch.romote_turn > 0.5f)
            {
                romote_turn_last = ch.romote_turn;
                Remote_State = R_TASK_ROTATION;
            }
            switch(Remote_State)
            {
                case R_IDLE:
                    balance_control_hold2_up_lqr_remote(ch.target_pitch_channel, ch.target_gz_channel, 0.0f);
                    break;
                case R_TASK_ROTATION:
                    if(TASK_FINISH == self_rotation(-720, &remote_rotation_struct))
                    {
                        Remote_State = R_IDLE;
                    }
                    break;
            }
            break;



        
    





        default:
            State = STOP;
    }

    }
}







//-------------------------------------------------------------------------------------------------------------------
//科目1
/*
    遥控器采点


*/
//粗采点
//使用CH5开始采点模式
//使用CH6,按压一次采点一次
uint8_t get_single_flag = 0;
uint16_t index = 1;
float get_point_channel_last;

void get_point(void)
{
    
    if(ch.start_or_stop_get_point_channel > 0.2f && ch.start_or_stop_get_point_channel < 0.7f)
    {
        
        if(ch.get_point_channel != get_point_channel_last)
        {
            if(index <= 250)
            {
            index ++;
            get_point_channel_last = ch.get_point_channel;
            coordinate.target_coordinate_state.target_coordinate_x[index] = coordinate.coordinate_state.current_x;
            coordinate.target_coordinate_state.target_coordinate_y[index] = coordinate.coordinate_state.current_y;
            coordinate.target_coordinate_state.target_coordinate_num = index;
            }
        }
        //取点
    }
    else if(ch.start_or_stop_get_point_channel > 0.7f)
    {
        index = 0;
        memset(coordinate.target_coordinate_state.target_coordinate_x, 0, sizeof(coordinate.target_coordinate_state.target_coordinate_x));
        memset(coordinate.target_coordinate_state.target_coordinate_y, 0, sizeof(coordinate.target_coordinate_state.target_coordinate_y));
    }
    else if(ch.start_or_stop_get_point_channel < 0.2f)
    {
        
    }
}

