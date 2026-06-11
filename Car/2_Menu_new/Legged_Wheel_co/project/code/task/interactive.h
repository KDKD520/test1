#ifndef __INTERACTIVE_H
#define __INTERACTIVE_H

#include "zf_common_headfile.h"
#include "driver/self_driver_exti.h"   //逐飞库外部中断改进
#include "part_task/balance_test.h"

typedef struct{
    char* name;             //菜单项名称
    void* sub_menu;         //下一级菜单
    //void* parent_menu;      //父菜单指针 //>按钮受限，退出采用新建一级子菜单为上一级菜单
    void(*exec_func)(void); //执行函数 
    uint8_t exec_func_flag;   //执行函数标志位，0：不执行 1：执行
    uint8_t exec_func_way;    //执行函数方式，0：单次显示 1：按菜单显示函数频率显示
}Menu;


extern Menu main_menu[];
extern Menu sub1_menu_state[];
extern Menu sub1_menu_rshow[];
extern Menu sub1_menu_tcmds[];
extern Menu sub1_menu_contrl[];

extern Menu sub2_menu_state_imu[];
extern Menu sub2_menu_state_ecupid[];
extern Menu sub2_menu_state_remove[];

extern Menu sub2_menu_tcmds_ecu[];


extern Menu sub2_menu_contrl_remote[];


extern Menu sub3_menu_tcmds_ecu_stpwm[];
void menu_show(void);
void menu_key_update(void);
void interactive_menu_init(void);
void vPartTask_show_ecu(void);

void remote_mode_switch(void);
void menu_run(void);


void vPartTask_show_camera_step(void);






#endif
