#ifndef MCU_UART_TASK_H
#define MCU_UART_TASK_H

#include "zf_common_headfile.h"
#include <stdint.h>
#include "module/imu_posture_kalman_filter.h"
#include "part_task/small_driver_uart_control.h"
#include "part_task/ins_task.h"

//无线模式，使用无线串口1     使用遥控接收器0
#define WIRELESS_NODE   0

//*与上位机的相互通信--------------------------------------------------------------------------------------------

//执行指令类型枚举
typedef enum{
    CMD_NULL = 0x00,
    CMD_AUTO = 0x01,
    CMD_REMOTE = 0x02
}Cmd_1;                 

//MCU执行枚举
typedef enum{
    CMD_RUM_NULL = 0x00,
    CMD_IPS_SHOW = 0x01,
    CMD_UART_SHOW = 0x02,
}Cmd_2;


//IPS显示枚举
typedef enum{
    CMD_IPS_NULL = 0x00,
    CMD_IMU_SHOW = 0x01,        //显示IMU数据
    CMD_ESC_SHOW = 0x02,        //显示电调数据
}IpsShowCmd_Struct;


typedef struct{
    uint8_t byte1;
    uint8_t byte2;
    uint8_t reserved[2];            //帧头

    uint8_t cmd_1;              
    uint8_t cmd_2;
    uint8_t cmd_3;
    
    uint8_t reserved_check[3];      //帧尾+校验位
    uint8_t check;
}UartCmd_Struct;


extern UartCmd_Struct uart_cmd;
void vPartTask_mcu_debug_uart_init(void);
void mcu_uart_send_data_wl(void);
void uart_rx_interrupt_handler (void);   //声明在isr.c, 在uart6 和uart2中触发


















//*与电调mcu的相互通信--------------------------------------------------------------------------------------------
typedef enum{
    NOLMAL,         //默认正常
    ERROR,          //错误
    NONE,           //不使用
}error_enum;

typedef enum{
    PRO_INACTIVE,   //保护未触发
    PRO_ACTIVE,     //保护触发
}protect_enum;



typedef struct{
    float target_speed_left;        //主要给腿部电机用
    float target_speed_right;       //主要给腿部电机用
    float target_height;            //主要给关节电机用
    float target_gyro_z;            //用于转向控制
}__McuControl;
typedef struct{
    float pitch;
    float roll;
    float yaw; //一般esc_mcu不用
}__McuPosture;

typedef struct{
    __McuControl control;
    __McuPosture posture_angle;
}Mcu_data;



typedef struct{
    uint8_t byte1;
    uint8_t byte2;
    uint8_t reserved[2];            //帧头

    Mcu_data mcu_data;
    
    uint8_t reserved_check[3];      //帧尾+校验位
    uint8_t check;
}Mcu_Tx;
typedef Mcu_Tx EscMcu_Rx;
//Mcu控制指令结构体--------------------------------------------------------------------------------







//电机错误
typedef struct{
    error_enum menc15a_error;
    error_enum hall_error;
    error_enum motor_ntc_protect;       //初始化0 代表NOLMAL  出错赋值1 代表ERROR
}__MotorError;

//电机必要数据
typedef struct{
    float real_speed;
    float real_position;
    float zero_electric_angle;
    float pole_pairs;
    __MotorError error;
    protect_enum locked_protect;
}__MotorData;



//所有电机状态
typedef struct{
    __MotorData motor1_backward_data;
    __MotorData motor2_wheel_data;
    __MotorData motor3_forward_data;
}__Motor_State;

typedef struct{
    
    protect_enum over_current_protect;
    //后续有电流检测等 添加过流保护等
}__EscMcu_State;

typedef struct{
    __EscMcu_State escmcu_state;
    __Motor_State motor_state;
}EscMcu_data;


typedef struct{
    uint8_t byte1;
    uint8_t byte2;
    uint8_t reserved[2];

    EscMcu_data esc_mcu_data;//以后加数据4个字节地加

    uint8_t reserved_check[3];
    uint8_t check;
}EscMcu_Tx;
typedef EscMcu_Tx Mcu_Rx;
//EscMcu反馈结构体--------------------------------------------------------------------------------




typedef struct{
    uint8_t i;
}esc_debug_show;

void vPartTask_mcu_to_escmcu_uart_init(void);
void mcu_uart_send_data(void);

void mcu_to_ecu_uart_send_data(void);









//zf电调修改
typedef struct{
    float target_speed;
    float target_gyro_z;
    float target_height;
}Debug_Struct;
extern Debug_Struct debug_struct;
void vPartTask_mcu_debug_init(void);
#endif
