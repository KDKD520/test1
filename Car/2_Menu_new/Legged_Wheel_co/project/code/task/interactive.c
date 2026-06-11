#include "interactive.h"
#include "task/schedule.h"
#include "part_task/ips_task.h"
#include "part_task/mcu_uart_task.h"
#include "part_task/ins_task.h"
//显示摄像头
#include "part_task/ips_display.h"

// 需要用到 handle_shared_frame，所以包含对应头文件
#include "part_task/shared_memory.h"

//=========================================================================================//
                            /* 菜单触发的摄像头独占显示函数 */

// 外部变量声明
extern volatile uint8_t rescue_key_flag;
extern Menu *current_menu_last;
extern uint8_t interactive_menu_cursor_last;
// 外部变量声明
extern volatile shared_mem_t shared_data;   // 定义在 shared_memory.c 中
#define CMD_JUMP     0x02                   // 与 shared_memory.c 中的值保持一致
// 菜单触发的摄像头独占显示函数
void vPartTask_show_camera_step(void)
{
    // 每次进入摄像头模式时，先清屏一次
    static uint8_t need_clear = 1;
    if (need_clear)
    {
        need_clear = 0;
        ips200_clear();
    }

    // 检查退出键
    if (rescue_key_flag == 1)
    {
        rescue_key_flag = 0;
        current_menu_last[interactive_menu_cursor_last].exec_func_flag = 0;
        need_clear = 1;   // 下次进入时重新清屏
        ips200_clear();
        return;
    }

    // 正常处理共享内存（图像 + 文字 + JUMP），无论是否有新帧，至少刷新一次显示
    handle_shared_frame();

    // 如果当前没有新帧，但也强制显示现有图像和文字，避免黑屏
    // 实际上 handle_shared_frame 内部已经处理了帧就绪的情况，没有新帧时不会重绘，
    // 但之前已经画过的内容还在，所以不需要额外处理。
}


//=========================================================================================//
/*
1~6行
第一列
*/
#define DOWN_KEY                     (p23_1)
#define ENTER_KEY                    (p23_3)
#define RESCUE_KEY                   (p23_4)
uint8_t down_key_flag = 0;
uint8_t enter_key_flag = 0;

volatile uint8_t rescue_key_flag = 0;


uint8_t down_key_real_times = 0;        //稳定3次才算按下


uint8_t interactive_menu_cursor = 1;            //交互菜单光标位置
uint8_t interactive_menu_cursor_last = 1;        //交互菜单上一次光标位置
uint8_t interactive_menu_total_lines = 5;       //交互菜单当前层总行数

Menu* current_menu = main_menu;
Menu* current_menu_last = main_menu;



//格式： {"名称", &子菜单, 函数名（函数指针）, 执行函数标志位， 执行函数方式}
                                                            //1wei
//主菜单
Menu main_menu[] ={
    {"         main_menu         ", NULL, NULL, 0, 0},//当前菜单
    {"state ", &sub1_menu_state, NULL, 0, 0},
    {"rshow ", &sub1_menu_rshow, NULL, 0, 0},
    {"tcmds ", &sub1_menu_tcmds, NULL, 0, 0},
    {"contrl", &sub1_menu_contrl, NULL, 0, 0},
};

//一级子菜单 对应state
Menu sub1_menu_state[] ={
    {"     sub1_menu_state       ", NULL, NULL, 0, 0},
    {"imu   ", &sub2_menu_state_imu, NULL, 0, 0},
    {"ecupid", &sub2_menu_state_ecupid, NULL, 0, 0},
    {"remote", &sub2_menu_state_remove, NULL, 0, 0},
    {"esc   ", &main_menu, NULL, 0, 0},
};

//一级子菜单 对应rshow
Menu sub1_menu_rshow[] ={
    {"     sub1_menu_rxshow      ", NULL, NULL, 0, 0},
    {"debug ", NULL, vPartTask_show_debug, 0, 1},
    {"ecu   ", NULL, vPartTask_show_ecu, 0, 1},
    {"camera", NULL, vPartTask_show_camera_step, 0, 2},   // 独占屏幕显示摄像头
    {"esc   ", &main_menu, NULL, 0, 0},
};

//一级子菜单 对应tcmds 
Menu sub1_menu_tcmds[] ={
    {"     sub1_menu_txcmds     ", NULL, NULL, 0, 0},
    {"debug ", NULL, NULL, 0, 1},
    {"ecu   ", &sub2_menu_tcmds_ecu, NULL, 0, 0}, 
    {"      ", NULL, NULL, 0, 0},
    {"esc   ", &main_menu, NULL, 0, 0},
};

//一级子菜单 对应contrl
Menu sub1_menu_contrl[] ={ 
    {"     sub1_menu_contrl     ", NULL, NULL, 0, 0},
    {"debug ", NULL, NULL, 0, 1},
    {"auto  ", &sub2_menu_tcmds_ecu, NULL, 0, 0}, 
    {"remote", &sub2_menu_contrl_remote, NULL, 0, 0},
    {"esc   ", &main_menu, NULL, 0, 0},
};


//二级子菜单 对应sub1 state
Menu sub2_menu_state_imu[] ={
    {"   sub2_menu_state_imu     ", NULL, NULL, 0, 0},
    {"imu  ", NULL, vPartTask_show_imu_all, 0, 1},
    {"imu_p", NULL, vPartTask_show_imu_posture, 0, 1},
    {"imu_c", NULL, vPartTask_Imu_calibration, 0, 0},
    {"esc  ", &sub1_menu_state, NULL, 0, 0},
};

//二级子菜单 对应sub1 state
Menu sub2_menu_state_ecupid[] ={
    {"   sub2_menu_state_ecupid  ", NULL, NULL, 0, 0},
    {"showpid", NULL, vPartTask_show_ecu_pid, 0, 1},
    {"start  ", NULL, balance_param_first_set, 0, 0},
    {"s_z_set", NULL, balance_param_set_and_pitch_zero, 0, 0},
    {"esc   ", &sub1_menu_state, NULL, 0, 0},
};

//二级子菜单 对应sub1 state
Menu sub2_menu_state_remove[] ={
    {"   sub2_menu_state_remote  ", NULL, NULL, 0, 0},
    {"rawdata", NULL, vPartTask_show_remote_channel_data, 0, 1},
    {"mode_sw", NULL, remote_mode_switch, 0, 0},
    {"showpid", NULL, vPartTask_show_ecu_pid, 0, 1},
    {"esc   ", &sub1_menu_state, NULL, 0, 0},
};

//二级子菜单 对应sub1 tcmds  //只发一次
Menu sub2_menu_tcmds_ecu[] ={
    {"   sub2_menu_tcmds_ecu     ", NULL, NULL, 0, 0},
    {"gsped", NULL, small_driver_get_speed, 0, 0},
    {"stpwm", &sub3_menu_tcmds_ecu_stpwm, NULL, 0, 0},
    {"     ", NULL, NULL, 0, 0},
    {"esc  ", &sub1_menu_tcmds, NULL, 0, 0},
};


//二级子菜单 对应contrl debug
Menu sub2_menu_contrl_debug[] ={ 
    {"  sub2_menu_contrl_debug  ", NULL, NULL, 0, 0},
    {"debug ", NULL, NULL, 0, 0},
    {"auto  ", NULL, NULL, 0, 0}, 
    {"remote", NULL, NULL, 0, 0},
    {"esc   ", &sub1_menu_contrl, NULL, 0, 0},
};

//二级子菜单 对应contrl remote
Menu sub2_menu_contrl_remote[] ={ 
    {"   sub2_menu_state_remote  ", NULL, NULL, 0, 0},
    {"rawdata", NULL, vPartTask_show_remote_channel_data, 0, 1},
    {"mode_sw", NULL, remote_mode_switch, 0, 0},
    {"showpid", NULL, vPartTask_show_ecu_pid, 0, 1},
    {"esc    ", &sub1_menu_contrl, NULL, 0, 0},
};







int16_t left_duty = 0;
int16_t right_duty = 0;
void small_driver_set_duty_self2(void)
{
    small_driver_set_duty(1000, 1000);
}
void small_driver_set_duty_self1(void)
{
    small_driver_set_duty(1000, -1000);
}
void small_driver_set_duty_self0(void)
{
    small_driver_set_duty(0, 0);
}
//三级子菜单 对应sub2 tcmds ecu  //f -10000~10000
Menu sub3_menu_tcmds_ecu_stpwm[] ={
    {" sub3_menu_tcmds_ecu_stpwm ", NULL, NULL, 0, 0},
    {"s++  ", NULL, small_driver_set_duty_self2, 0, 0},
    {"s0   ", NULL, small_driver_set_duty_self0, 0, 0},
    {"s+-  ", NULL, small_driver_set_duty_self1, 0, 0},
    {"esc  ", &sub2_menu_tcmds_ecu, NULL, 0, 0},
};




void interactive_menu_init(void)
{
    self_exti_init_bias(DOWN_KEY, exti_trigger_falling, GPIO_HIGH);
    self_exti_init_bias(ENTER_KEY, exti_trigger_falling, GPIO_HIGH);        
    self_exti_init_bias(RESCUE_KEY, exti_trigger_falling, GPIO_HIGH);//初始化按键外部中断
    interactive_menu_total_lines = sizeof(main_menu)/sizeof(main_menu[0]);  //刚开始在主菜单
}

void menu_key_update(void)
{   //======================================================================//
     /*========== 新增：检查是否处于独占显示模式（way==2 且正在执行） ==========*/
    uint8_t is_exclusive_mode = 0;
    Menu* exclusive_item = NULL;
    if (current_menu_last != NULL && interactive_menu_cursor_last < interactive_menu_total_lines) {
        exclusive_item = &current_menu_last[interactive_menu_cursor_last];
        if (exclusive_item->exec_func_way == 2 && exclusive_item->exec_func_flag == 1) {
            is_exclusive_mode = 1;
        }
    }

    // ========== 独占模式下的按键处理 ==========
    if (is_exclusive_mode) {
        // 处理紧急停止（保留原 rescue 功能，但不退出独占模式）
        if (rescue_key_flag == 1) {
            rescue_key_flag = 0;
            balance_stop();
        }

        // 按下进入键：退出独占显示模式
        if (enter_key_flag == 1) {
            enter_key_flag = 0;

            // 清除该菜单项的执行标志，停止摄像头显示
            exclusive_item->exec_func_flag = 0;

            // 清屏并恢复菜单光标到进入前的选项（即摄像头菜单项）
            ips200_clear();
            interactive_menu_cursor = interactive_menu_cursor_last;   // 恢复到摄像头所在行
            // 注意：current_menu 仍然指向 sub1_menu_rshow，无需改变

            // 强制刷新一次菜单显示（置标志并立即调用显示函数）
            menu_show_pit_flag = 1;
            menu_show();
        }

        // 忽略方向键（下键）及其他普通按键（上下键等，目前代码中只有下键）
        if (down_key_flag == 1) {
            down_key_flag = 0;   // 清标志，不做任何操作
        }
        // 若有上键或其他按键，同样忽略
        // 注意：不执行后续的普通菜单逻辑，直接返回
        return;
    }

    // ========== 原有普通菜单导航逻辑（未处于独占模式时） ==========
    if(down_key_flag == 1)  //光标下移
    {
        down_key_flag = 0;
        //? 抖动不明显，暂时不用消抖
        interactive_menu_cursor = (interactive_menu_cursor + 1) % interactive_menu_total_lines;
        if(interactive_menu_cursor == 0) interactive_menu_cursor = 1;//第0行不显示光标

    }
    if(enter_key_flag == 1) //进入下一级菜单或者执行函数
    {
        current_menu_last->exec_func_flag = 0; //进入下一级菜单前先把当前菜单的执行函数标志位置0，避免进入下一级菜单后上一级菜单的函数还在执行
        enter_key_flag = 0;
        
        if(current_menu[interactive_menu_cursor].sub_menu != NULL)          //有下一级菜单
        {
            //清屏
            ips200_clear();
            //进入下一级菜单并重置光标
            current_menu = current_menu[interactive_menu_cursor].sub_menu;  
            interactive_menu_cursor = 1;

            //保存当前菜单和光标位置（用于显示）
            current_menu_last = current_menu; 
            interactive_menu_cursor_last = interactive_menu_cursor;

            //更新当前菜单的总行数//>后续添加菜单时补充
            if(current_menu == main_menu)               interactive_menu_total_lines = sizeof(main_menu)/sizeof(main_menu[0]);
            else if(current_menu == sub1_menu_state)    interactive_menu_total_lines = sizeof(sub1_menu_state)/sizeof(sub1_menu_state[0]);
            else if(current_menu == sub1_menu_rshow)    interactive_menu_total_lines = sizeof(sub1_menu_rshow)/sizeof(sub1_menu_rshow[0]);

        }
        else if(current_menu[interactive_menu_cursor].sub_menu == NULL)     //没有下一级菜单
        {
            if(current_menu[interactive_menu_cursor].exec_func != NULL)     //有函数执行函数
            {
                current_menu_last[interactive_menu_cursor_last].exec_func_flag = 0;//取消上一次的标志位
                current_menu[interactive_menu_cursor].exec_func_flag = 1; //执行函数标志位置1，在显示函数里执行一次后重置为0
                
                //清屏
                ips200_clear();
                //保存当前菜单和光标位置（用于显示）
                current_menu_last = current_menu; 
                interactive_menu_cursor_last = interactive_menu_cursor;
            }
            else                                                            //没有函数就清空屏幕下半部分显示结果
            {
                //清屏
                ips200_clear();                                             
            }
            interactive_menu_cursor = 1;                                    //执行完重置光标
        }
    }

    if (rescue_key_flag == 1)
    {
        rescue_key_flag = 0;

        balance_stop();
    }
}

void menu_show(void)
{
                         /*独占显示模式优先处理*/
//======================================================================//

    if(current_menu_last[interactive_menu_cursor_last].exec_func_way == 2 &&
    current_menu_last[interactive_menu_cursor_last].exec_func_flag == 1)
    {
        current_menu_last[interactive_menu_cursor_last].exec_func();
        return;  // 不画菜单
    }
//======================================================================//

if(menu_show_pit_flag == 1)
    {
        menu_show_pit_flag = 0;

        //光标
        for(int i = 0; i < 20; i ++)
        {
            if(i == interactive_menu_cursor) continue;
            ips200_show_char(0*8, i*16, ' ');
        }
        ips200_show_char(0*8, interactive_menu_cursor*16, '>');


        //显示菜单
        
        for(int i = 0; i < interactive_menu_total_lines; i ++)
        {
            ips200_show_string(2*8, i*16, current_menu[i].name);
        }


        //具体数据显示
        if(current_menu_last[interactive_menu_cursor_last].exec_func_flag == 1 && current_menu_last[interactive_menu_cursor_last].exec_func != NULL)    //执行函数标志位为1且函数指针不为空才执行
        {
            if(current_menu_last[interactive_menu_cursor_last].exec_func_way != 1)  //如果显示方式是单次显示
            {
                current_menu_last[interactive_menu_cursor_last].exec_func_flag = 0; //执行一次后重置为0
            }
            current_menu_last[interactive_menu_cursor_last].exec_func();
        }
    }
    
}



//遥控模式切换
void remote_mode_switch(void)
{
    remote_mode = (remote_mode + 1) % 3; //0->1->2->0
}


void menu_run(void)
{
    menu_key_update();
    menu_show();
}