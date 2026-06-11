#ifndef __SCHEDULE_H
#define __SCHEDULE_H
#include "zf_common_headfile.h"


typedef enum{
    REMOTE_NORMAL,
    REMOTE_LOST,        //当遥控器信号丢失时，进入遥控丢失状态，执行相应的安全措施
    REMOTE_ERROR,
}RemoteState;           //第二层状态机 遥控状态机

typedef enum{
    MODE_DEBUG,
    MODE_AUTO,
    MODE_REMOTE,
}MainState;             //第一层状态机 主状态机



extern volatile uint8_t ins_pit_flag;
extern volatile uint8_t ips_pit_flag;
extern volatile uint8_t balance_pit_flag;
extern volatile uint8_t menu_show_pit_flag;

void schedule_init(void);
void schedule_run(void);


#endif
