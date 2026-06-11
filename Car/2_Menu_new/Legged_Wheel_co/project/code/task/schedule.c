#include "schedule.h"

#define IPS_PIT     PIT_CH0             //屏幕pit
#define INS_PIT     PIT_CH1             //惯性导航pit

#define BALANCE_PIT  PIT_CH2             //平衡控制pit

void schedule_init(void)
{
    //timer
    timer_init(TC_TIME2_CH0, TIMER_US);     //作为系统时间基准
    timer_start(TC_TIME2_CH0);              //由于是uint类型，可不考虑溢出

    pit_ms_init(IPS_PIT, 100);              
    pit_ms_init(INS_PIT, 1); 
    pit_ms_init(BALANCE_PIT, 1);

}


//tim_count
uint32_t last_tim;
uint32_t main_delta_tim = 0;                    //记录主循环是否阻塞
//查看主循环是否堵塞
void schedule_run(void)
{
    main_delta_tim = timer_get(TC_TIME2_CH0) - last_tim;
    last_tim = timer_get(TC_TIME2_CH0);
}

volatile uint8_t ips_pit_flag = 0;
volatile uint8_t ins_pit_flag = 0;
volatile uint8_t balance_pit_flag = 0;
volatile uint8_t menu_show_pit_flag = 0;

