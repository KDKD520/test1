#ifndef __TASKS_H
#define __TASKS_H


//utils include
#include "utils/data_process.h"   


//servo
#include "part_task/servo.h"


//part_task  include
#include "part_task/balance_test.h"
#include "part_task/ins_task.h"
#include "part_task/ips_task.h"
#include "part_task/mcu_uart_task.h"
#include "part_task/small_driver_uart_control.h"

//
#include "task/robot_state.h"
#include "task/schedule.h"


//cam
#include "part_task/shared_memory.h"
#include "part_task/ips_display.h"





//init
void vTask_init(void);
void vTask_run(void);
void get_point(void);

extern float get_point_channel_last;
extern float romote_turn_last;



typedef struct{
    float yaw_sum;
}Self_Rotation_Struct;


extern Self_Rotation_Struct remote_rotation_struct;
extern Self_Rotation_Struct point_rotation_struct;






//-------------------------------------------------------------------------------------------------------------------
//无线串口任务

//无线串口初始化任务
void vTask_wireless_uart_init(void);
//无线串口获取imu数据
void vTask_wireless_uart_imu_data(void);
void begin_point_road(void);
void begin_point_road_2(void);


#endif