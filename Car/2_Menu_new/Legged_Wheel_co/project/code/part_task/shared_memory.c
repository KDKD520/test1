// shared_memory.c
#include "shared_memory.h"      // 自己的头文件（包含 shared_mem_t 定义、函数声明）
#include "ips_display.h"        // ips200_show_string, ips200_show_gray_image
#include "zf_common_headfile.h" // 系统头文件、printf、MT9V03X_W 等
#include "string.h"             // sprintf

// 共享内存实例（两个核心各有一个定义，但指向同一物理地址）
#pragma location = 0x28001000
__no_init volatile shared_mem_t shared_data;

// 指令宏
#define CMD_NONE  0x00
#define CMD_JUMP  0x02

// ======================= 等待 CM7_0 就绪 =======================
uint8_t wait_cm70_ready(void)
{
    uint32_t wait_count = 0;
    while (shared_data.cm70_ready == 0 && wait_count < 100)
    {
        system_delay_ms(10);
        wait_count++;
    }
    if (shared_data.cm70_ready == 1)
    {
        ips200_show_string(0, 16, "CM7_0 ready");
        wireless_uart_send_string("CM7_0 ready\r\n");
        return 1;
    }
    else
    {
        ips200_show_string(0, 16, "CM7_0 timeout");
        wireless_uart_send_string("CM7_0 timeout!\r\n");
        return 0;
    }
}

// ======================= 处理并显示一帧图像及调试信息 =======================
void process_and_display_frame(void)
{
    // 1. 每帧都刷新图像（无间隔限制）
    SCB_InvalidateDCache_by_Addr((uint32_t *)shared_data.image_dwords,
                                 sizeof(shared_data.image_dwords));

    // 调试打印（可后续删除）
    uint8_t *test = (uint8_t *)shared_data.image_dwords;
    printf("img[0]=%d, img[100]=%d, img[1000]=%d\r\n", test[0], test[100], test[1000]);

    // 显示图像
    ips200_show_gray_image(
        0, 0,
        (const uint8 *)shared_data.image_dwords,
        MT9V03X_W, MT9V03X_H,
        MT9V03X_W, MT9V03X_H,
        0
    );

    // 2. 更新文字调试信息
    SCB_CleanInvalidateDCache_by_Addr((uint32_t *)&shared_data.debug_image_max_gray,
                                      6 * sizeof(uint32_t));

    uint32_t detected     = shared_data.step_detected;
    uint32_t step_row     = shared_data.step_row;
    uint32_t max_edges    = shared_data.step_max_edges;
    uint32_t density_x100 = shared_data.step_density_x100;

    char buf[64];

    // 台阶状态
    if (detected)
        sprintf(buf, "S:Y R:%lu", step_row);
    else
        sprintf(buf, "S:N R:%lu", step_row);
    ips200_show_string(0, 0, buf);

    // 灰度信息
    sprintf(buf, "Mx:%lu Av:%lu", shared_data.debug_image_max_gray,
            shared_data.debug_image_avg_gray);
    ips200_show_string(0, 48, buf);

    // 边缘点数与密度
    sprintf(buf, "E:%lu D%%:%lu", max_edges, density_x100);
    ips200_show_string(0, 80, buf);
}

// ======================= 强制立即显示当前图像及信息（用于首次进入摄像头模式） =======================
void force_display_frame(void)
{
    // 1. 读取最新图像
    SCB_InvalidateDCache_by_Addr((uint32_t *)shared_data.image_dwords,
                                 sizeof(shared_data.image_dwords));

    // 2. 显示图像
    ips200_show_gray_image(
        0, 0,
        (const uint8 *)shared_data.image_dwords,
        MT9V03X_W, MT9V03X_H,
        MT9V03X_W, MT9V03X_H,
        0
    );

    // 3. 显示调试文字
    SCB_CleanInvalidateDCache_by_Addr((uint32_t *)&shared_data.debug_image_max_gray,
                                      6 * sizeof(uint32_t));

    uint32_t detected     = shared_data.step_detected;
    uint32_t step_row     = shared_data.step_row;
    uint32_t max_edges    = shared_data.step_max_edges;
    uint32_t density_x100 = shared_data.step_density_x100;

    char buf[64];
    if (detected)
        sprintf(buf, "S:Y R:%lu", step_row);
    else
        sprintf(buf, "S:N R:%lu", step_row);
    ips200_show_string(0, 0, buf);

    sprintf(buf, "Mx:%lu Av:%lu", shared_data.debug_image_max_gray,
            shared_data.debug_image_avg_gray);
    ips200_show_string(0, 48, buf);

    sprintf(buf, "E:%lu D%%:%lu", max_edges, density_x100);
    ips200_show_string(0, 80, buf);
}

// ======================= 共享内存帧处理（图像 + JUMP 指令） =======================
void handle_shared_frame(void)
{
    // 检查新图像
    SCB_CleanInvalidateDCache_by_Addr((uint32_t *)&shared_data.frame_ready, sizeof(uint32_t));
    if (shared_data.frame_ready == 1)
    {
        shared_data.frame_ready = 0;
        SCB_CleanDCache_by_Addr((uint32_t *)&shared_data.frame_ready, sizeof(uint32_t));
        process_and_display_frame();
    }

    // 检查 JUMP 命令
    SCB_CleanInvalidateDCache_by_Addr((uint32_t *)&shared_data.cmd_ready, sizeof(uint32_t));
    if (shared_data.cmd_ready == 1)
    {
        SCB_CleanInvalidateDCache_by_Addr((uint32_t *)&shared_data.cmd_to_cm71, sizeof(uint32_t));
        if (shared_data.cmd_to_cm71 == CMD_JUMP)
        {
            ips200_show_string(0, 16, "JUMP!         ");
            wireless_uart_send_string("jump\r\n");
        }
        shared_data.cmd_ready = 0;
        SCB_CleanDCache_by_Addr((uint32_t *)&shared_data.cmd_ready, sizeof(uint32_t));
    }
}