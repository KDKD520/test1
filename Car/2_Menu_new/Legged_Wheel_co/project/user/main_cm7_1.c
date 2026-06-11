#include "zf_common_headfile.h"

#include "task/tasks.h"         //任务
#include "task/schedule.h"      //任务时间调度
#include "task/interactive.h"



int main(void)
{
    clock_init(SYSTEM_CLOCK_250M); 	
    debug_init();   
    system_delay_ms(500);
    flash_init();
    //=============================================//
    ips_display_init();
    wait_cm70_ready();
    //=============================================//


    //task
    interactive_menu_init();
    vTask_init();
    schedule_init();
    

    while(true)
    {      
        menu_run();
        vTask_run();
        schedule_run();
        
        
    }
}
