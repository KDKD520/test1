#include "ips_display.h"
#include "zf_common_headfile.h"

#include "part_task/shared_memory.h"   // 为了 handle_shared_frame() 声明
#include "task/interactive.h"          // 为了 current_menu_last 等


// 屏幕类型，根据你的硬件选择
#define IPS200_TYPE  IPS200_TYPE_SPI   // SPI 接口屏幕
// #define IPS200_TYPE  IPS200_TYPE_PARALLEL8  // 8位并口屏幕

// 摄像头图像（外部声明）
extern uint8_t mt9v03x_image[MT9V03X_H][MT9V03X_W];

void ips_display_init(void)
{
    ips200_init(IPS200_TYPE);
    ips200_clear();
    ips200_show_string(0, 0, "CM7_1 start...");
    wireless_uart_send_string("CM7_1 start\r\n");

}

// 显示当前摄像头图像
void ips_display_show_camera(void)
{
    ips200_displayimage03x((const uint8 *)mt9v03x_image, MT9V03X_W, MT9V03X_H);
}



