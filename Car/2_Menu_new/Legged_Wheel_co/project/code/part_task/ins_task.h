#ifndef __INS_TASK_H
#define __INS_TASK_H


#include "module/imu_posture.h"       //获取姿态角
#include "module/imu_posture_kalman_filter.h"
#include "driver/self_driver_exti.h"   //逐飞库外部中断改进
#include "task/robot_state.h"

typedef struct{
    float current_x;            
    float current_y;            //当前坐标

    float coordinate_angle;     //起点到终点的向量方向角度
    float distance;             //距离
    float delta_x;              
    float delta_y;              //坐标差值
}Coordinate_state_parameter;
typedef struct{
    float target_coordinate_x[255];
    float target_coordinate_y[255];                      //设定目标坐标点
    uint8_t target_coordinate_num;                      //目标坐标点数量  代表包括起始点(0,0,0)->最后一点(x,y,index),末尾加上(0,0,0)
    uint8_t target_coordinate_index;                    //目标坐标索引
    uint8_t target_coordinate_reach_flag;               //目标坐标到达标志
    float target_gz;                                  //目标偏航角速度
    float target_pitch;                               //目标姿态角
}Target_coordinate_state_parameter;
typedef struct{
    float x_posture;
    float y_posture;

    float x_coordinate;     
    float y_coordinate;     //结合车头方向的调整

    Target_coordinate_state_parameter target_coordinate_state;      //目标坐标参数
    Coordinate_state_parameter coordinate_state;                    //坐标参数
    
    uint8_t target_num;
}Coordinate;



//说明 IMU任务初始化函数
//    在上电后获取之前校验的数值
void vPartTask_Imu_Init(void);
//说明 imu姿态解算
void vPartTask_Imu_Posture_Resolve(void);
//校验
void vPartTask_Imu_calibration(void);

void coordinate_state_parameter_updata(void);
void get_point_init(void);
void write_point(void);
State_Return_enum ins_go_to_destination_update(void);
State_Return_enum ins_go_to_destination_update_rode(void);

extern Coordinate coordinate;
extern uint8_t flag_get;//未到达

#endif