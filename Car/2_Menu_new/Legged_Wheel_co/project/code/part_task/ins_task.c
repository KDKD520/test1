#include "ins_task.h"
#include "task/schedule.h"
#include "part_task/balance_test.h"

//* IMU任务
#define FLASH_SECTION_INDEX                 (0)
#define ACCtoGYRO_factor_FLASH_PAGE_INDEX   (0)
#define IMU_offset_FLASH_PAGE_INDEX         (1)         //校准数据储存区
#define CALIBRATION_KEY                     (p20_1)     //校验按钮
#define CALIBRATION_LED                     (P19_0)     //判断校验进程LED

Coordinate coordinate = 
{
    .target_coordinate_state.target_coordinate_index = 1,
};

//说明 校验函数
//     计算imu_offset 以及 角速度配合加速度的校准系数
uint8_t Imu_calibration_success_flag = 1;               //1代表检验成功 外部中断置零
uint32_t calculate_offset_success_count = 0;

uint8_t calculate_offset_success_flag = 0;              //置0就校验
uint8_t calculate_ACCtoGYRO_factor_success_flag = 1;        //! 比例的差距通常是堵塞问题，看对应模块的deltaT是否符合预期
static void Imu_calibration(void)
{
    if(calculate_offset_success_flag != 1)
    {
        while(1)
        {
            if(imu_calculate_offset())
            {
                calculate_offset_success_count ++;
                if(calculate_offset_success_count >= 60000)
                {
                    calculate_offset_success_count = 0;
                    flash_union_buffer[0].float_type = imu_data.gyro.x.raw_offset.mean;
                    flash_union_buffer[1].float_type = imu_data.gyro.y.raw_offset.mean;
                    flash_union_buffer[2].float_type = imu_data.gyro.z.raw_offset.mean;
                    flash_write_page_from_buffer(FLASH_SECTION_INDEX,IMU_offset_FLASH_PAGE_INDEX, 3);
                    calculate_offset_success_flag = 1;
                    break;
                }
            }
        }
    }
    if(calculate_offset_success_flag) Imu_calibration_success_flag = 1;
}        











//说明 IMU任务初始化任务
//    在上电后获取之前校验的数值
void vPartTask_Imu_Init(void)
{
    gpio_init(CALIBRATION_LED, GPO, GPIO_HIGH, GPO_PUSH_PULL);              //校验LED初始化
    //self_exti_init_bias(CALIBRATION_KEY, exti_trigger_falling, GPIO_HIGH);  // 校验按钮外部中断初始化//>现在要改到菜单里

    imu_kalman_filter_init(&imu, 1, 1, 0.00050f);
    //imu_init();
    flash_read_page_to_buffer(FLASH_SECTION_INDEX, ACCtoGYRO_factor_FLASH_PAGE_INDEX, 1);
    ACCtoGYRO_factor = flash_union_buffer[0].float_type;
    flash_read_page_to_buffer(FLASH_SECTION_INDEX, IMU_offset_FLASH_PAGE_INDEX, 3);
    imu_data.gyro.x.raw_offset.mean = flash_union_buffer[0].float_type;
    imu_data.gyro.y.raw_offset.mean = flash_union_buffer[1].float_type;
    imu_data.gyro.z.raw_offset.mean = flash_union_buffer[2].float_type;
    
    get_point_init();
}
//说明 imu姿态解算任务
uint32_t time_last;
void vPartTask_Imu_Posture_Resolve(void)
{
    if(ins_pit_flag)
    {ins_pit_flag = 0;//>后续在task中使用
        
        uint32_t time = timer_get(TC_TIME2_CH0);
        uint32_t delta_time = time - time_last;
        imu.deltaT = delta_time;
        time_last = time;

        imu_kalman_filter_update(&imu, delta_time * 1e-6);

        float mean_speed = (debug_struct_pid.current_speed1 + debug_struct_pid.current_speed2)/2;
        coordinate.x_posture += mean_speed * cosf(imu.yaw * PI / 180.0f) * delta_time * 1e-6;//0.001f;
        coordinate.y_posture += mean_speed * sinf(imu.yaw * PI / 180.0f) * delta_time * 1e-6;//0.001f;
        coordinate.x_coordinate = -coordinate.y_posture;
        coordinate.y_coordinate = coordinate.x_posture;         //车头指向x正方向
        coordinate_state_parameter_updata();                    //更新目标点坐标
    }
    
}
//校验任务
void vPartTask_Imu_calibration(void)
{
    Imu_calibration_success_flag = 0;
    if(Imu_calibration_success_flag ==  0)
    {
        gpio_set_level(CALIBRATION_LED, GPIO_LOW);  //校验未结束——灯亮
        Imu_calibration();
    }
    if(Imu_calibration_success_flag == 1)
    {
        gpio_set_level(CALIBRATION_LED, GPIO_HIGH);  //校验结束——灯暗
    }
}




// 惯导任务

#define IMU_Point_FLASH_PAGE_INDEX         (2)         //校准数据储存区
void write_point(void)
{
    float target_coordinate_x_buffer[250];
    float target_coordinate_y_buffer[250];
    memcpy(target_coordinate_x_buffer, coordinate.target_coordinate_state.target_coordinate_x, sizeof(target_coordinate_x_buffer));
    memcpy(target_coordinate_y_buffer, coordinate.target_coordinate_state.target_coordinate_y, sizeof(target_coordinate_y_buffer));
    
    for(int i = 0; i < 250; i ++)
    {
        flash_union_buffer[i].float_type = target_coordinate_x_buffer[i];
    }
    for(int i = 0; i < 250; i ++)
    {
        flash_union_buffer[i+250].float_type = target_coordinate_y_buffer[i];
    }
    flash_union_buffer[500].uint8_type = coordinate.target_coordinate_state.target_coordinate_num;

    flash_write_page_from_buffer(FLASH_SECTION_INDEX, IMU_Point_FLASH_PAGE_INDEX, 512);
    coordinate.target_coordinate_state.target_coordinate_x[coordinate.target_coordinate_state.target_coordinate_num + 1] = 0.0f,
    coordinate.target_coordinate_state.target_coordinate_y[coordinate.target_coordinate_state.target_coordinate_num + 1] = 0.0f,
    coordinate.target_coordinate_state.target_coordinate_num ++;        //补上末尾
}
void get_point_init(void)
{
    flash_read_page_to_buffer(FLASH_SECTION_INDEX, IMU_Point_FLASH_PAGE_INDEX, 512);
    for(int i = 0; i < 250; i ++)
    {
        coordinate.target_coordinate_state.target_coordinate_x[i] = flash_union_buffer[i].float_type;
    }
    for(int i = 0; i < 250; i ++)
    {
        coordinate.target_coordinate_state.target_coordinate_y[i] = flash_union_buffer[i+250].float_type;
    }
    coordinate.target_coordinate_state.target_coordinate_num = flash_union_buffer[500].uint8_type;
}


//yaw调整， 输入当前坐标和目标坐标，输出target_gz


void coordinate_state_parameter_updata() //更新坐标参数
{
    //相关量计算
    uint8_t target_index = coordinate.target_coordinate_state.target_coordinate_index;
    float target_x = coordinate.target_coordinate_state.target_coordinate_x[target_index];
    float target_y = coordinate.target_coordinate_state.target_coordinate_y[target_index];
    float delta_x = target_x - coordinate.x_coordinate;
    float delta_y = target_y - coordinate.y_coordinate;
    float distance = sqrtf(delta_x * delta_x + delta_y * delta_y);
    float coordinate_angle = atan2f(delta_y, delta_x) / PI * 180.0;
    if(coordinate_angle < 0)    coordinate_angle += 360.0;
    
    //更新
    coordinate.coordinate_state.current_x = coordinate.x_coordinate;
    coordinate.coordinate_state.current_y = coordinate.y_coordinate;
    coordinate.coordinate_state.delta_x = delta_x;
    coordinate.coordinate_state.delta_y = delta_y;
    coordinate.coordinate_state.distance = distance;
    coordinate.coordinate_state.coordinate_angle = coordinate_angle;
    
}



/*
Y 车头
 |
/|\
 |
 |
 |
 |
 —————————————————> X
*/

//目的，调整方向
//思路，
//距离较远：实时调整方向、前进
//距离较近：换目标点

//* 应用时，采用状态机，处于目标点模式，
//* 就循环进行，第一次(0, 0, 0)     x坐标 y坐标 xy坐标索引
/*
    到达位置索引加一
    
*/

uint16_t counters = 0;
uint8_t flag_get = 0;//未到达
uint8_t ins_go_to_destination_flag = 1;//完成
State_Return_enum ins_go_to_destination_update(void)
{
    State_Return_enum return_value = TASK_RUNNING;  
    if(coordinate.target_coordinate_state.target_coordinate_index > coordinate.target_coordinate_state.target_coordinate_num)
    {
        ins_go_to_destination_flag = 1;     //整个流程完成
        State = BANLANCE;
    }
    
    float current_coordinate_angle = value_wrap_float(imu.yaw + 90.0f, 0.0f, 360.0f);//车头指向xy正方向
    
    if(coordinate.coordinate_state.distance > 0.30f) //距离大于10cm才调整方向
    {
        coordinate.target_coordinate_state.target_gz = constrain_float(value_wrap_float((coordinate.coordinate_state.coordinate_angle - current_coordinate_angle), -180.0f, 180.0f) * 0.010, -0.45f, 0.45f);
        coordinate.target_coordinate_state.target_pitch = constrain_float(coordinate.coordinate_state.distance * 3, -4.5, 4.5);
        if(coordinate.target_coordinate_state.target_pitch > 0.10f && coordinate.target_coordinate_state.target_pitch < 2.0f) coordinate.target_coordinate_state.target_pitch = 2.0f; //>距离较远时保持一定的前倾角
        if(coordinate.target_coordinate_state.target_pitch < -0.10f && coordinate.target_coordinate_state.target_pitch > -2.0f) coordinate.target_coordinate_state.target_pitch = -2.0f;
        if(coordinate.target_coordinate_state.target_pitch < 0.10f && coordinate.target_coordinate_state.target_pitch > -0.10f)
        {
            coordinate.target_coordinate_state.target_pitch = 0;
        }
        

    }
    
    else if(coordinate.coordinate_state.distance <= 0.30f)
    {
        
        flag_get = 1;
    }
    if(flag_get)
    {
        coordinate.target_coordinate_state.target_gz = 0; 
        coordinate.target_coordinate_state.target_pitch = 0;
        counters ++;
        if(counters > 500) //>在目标点停留一段时间
        {
            counters = 0;
            if(ins_go_to_destination_flag != 1)
            {
                coordinate.target_coordinate_state.target_coordinate_index ++;
                flag_get = 0;
            }
            

            return_value = TASK_FINISH;
            
            if(coordinate.target_coordinate_state.target_coordinate_index == coordinate.target_coordinate_state.target_coordinate_num)
            return_value = TASK_RUNNING;        //最后一位是补的 (0, 0)
            if(coordinate.target_coordinate_state.target_coordinate_index == 0 || coordinate.target_coordinate_state.target_coordinate_index == 1)
            return_value = TASK_RUNNING;
            //先用第一个位置，改串口
            
        }
        
    }

    return return_value;
}

State_Return_enum ins_go_to_destination_update_rode(void)
{
    State_Return_enum return_value = TASK_RUNNING;  
    if(coordinate.target_coordinate_state.target_coordinate_index > coordinate.target_coordinate_state.target_coordinate_num)
    {
        ins_go_to_destination_flag = 1;     //整个流程完成
        State = BANLANCE;
    }
    
    float current_coordinate_angle = value_wrap_float(imu.yaw + 90.0f, 0.0f, 360.0f);//车头指向xy正方向
    
    if(coordinate.coordinate_state.distance > 0.10f) //距离大于10cm才调整方向
    {
        coordinate.target_coordinate_state.target_gz = constrain_float(value_wrap_float((coordinate.coordinate_state.coordinate_angle - current_coordinate_angle), -180.0f, 180.0f) * 0.010, -0.45f, 0.45f);
        coordinate.target_coordinate_state.target_pitch = constrain_float(coordinate.coordinate_state.distance * 3, -4.5, 4.5);
        if(coordinate.target_coordinate_state.target_pitch > 0.001f && coordinate.target_coordinate_state.target_pitch < 4.0f) coordinate.target_coordinate_state.target_pitch = 4.0f; //>距离较远时保持一定的前倾角
        if(coordinate.target_coordinate_state.target_pitch < -0.001f && coordinate.target_coordinate_state.target_pitch > -4.0f) coordinate.target_coordinate_state.target_pitch = -4.0f;
        if(coordinate.target_coordinate_state.target_pitch < 0.001f && coordinate.target_coordinate_state.target_pitch > -0.05f)
        {
            coordinate.target_coordinate_state.target_pitch = 0;
        }
        

    }
    
    else if(coordinate.coordinate_state.distance <= 0.10f)
    {
        
        flag_get = 1;
    }
    if(flag_get)
    {
        coordinate.target_coordinate_state.target_gz = 0; 
        coordinate.target_coordinate_state.target_pitch = 0;
        counters ++;
        if(counters > 2) //>在目标点停留一段时间
        {
            counters = 0;
            if(ins_go_to_destination_flag != 1)
            {
                coordinate.target_coordinate_state.target_coordinate_index ++;
                flag_get = 0;
            }
            

            return_value = TASK_FINISH;
            
            if(coordinate.target_coordinate_state.target_coordinate_index == coordinate.target_coordinate_state.target_coordinate_num)
            return_value = TASK_RUNNING;        //最后一位是补的 (0, 0)
            //先用第一个位置，改串口
            
        }
        
    }

    return return_value;
}

//串口输出点位







