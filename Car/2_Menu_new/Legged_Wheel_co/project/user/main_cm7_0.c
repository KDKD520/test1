// main_cm7_0.c
// CM7_0 核心：摄像头采集、台阶检测(算法)、将图像与结果写入共享内存
#include "zf_common_headfile.h"
#include "part_task/shared_memory.h"
#include "part_task/cam.h"

#define CMD_NONE     0x00
#define CMD_JUMP     0x02

// 共享内存
#pragma location = 0x28001000
__no_init volatile shared_mem_t shared_data;

extern volatile uint8_t mt9v03x_finish_flag;
extern uint8_t mt9v03x_image[MT9V03X_H][MT9V03X_W];

int main(void)
{
    clock_init(SYSTEM_CLOCK_250M);
    debug_init();

    // 初始化摄像头
    while (mt9v03x_init())
    {
        system_delay_ms(500);
    }

    // 初始化共享内存控制字段
    shared_data.cm70_ready = 1;
    shared_data.heartbeat = 0;
    shared_data.cmd_to_cm71 = CMD_NONE;
    shared_data.cmd_ready = 0;
    shared_data.frame_ready = 0;
    // 初始化调试字段
    shared_data.step_detected = 0;
    shared_data.step_row = 0;
    shared_data.step_max_edges = 0;
    shared_data.step_density_x100 = 0;

    printf("CM7_0 ready.\r\n");

    uint32_t counter = 0;
    while (1)
    {
        // 等待摄像头帧完成
        if (mt9v03x_finish_flag)
        {
            mt9v03x_finish_flag = 0;

            // 心跳
            shared_data.heartbeat = counter++;
            SCB_CleanDCache_by_Addr((uint32_t *)&shared_data.heartbeat, sizeof(uint32_t));

            // 拷贝图像到共享内存（供 CM7_1 调试显示）
            memcpy((void *)shared_data.image_dwords, mt9v03x_image, sizeof(mt9v03x_image));
            SCB_CleanDCache_by_Addr((uint32_t *)shared_data.image_dwords, sizeof(shared_data.image_dwords));

            // 通知 CM7_1 新图像就绪
            shared_data.frame_ready = 1;
            SCB_CleanDCache_by_Addr((uint32_t *)&shared_data.frame_ready, sizeof(uint32_t));

            // 图像处理：计算全局灰度（调试用）
            uint8_t *img = (uint8_t *)shared_data.image_dwords;
            uint32_t sum = 0;
            uint8_t max_gray = 0;
            uint32_t total_pixels = MT9V03X_H * MT9V03X_W;
            for (uint32_t i = 0; i < total_pixels; i++)
            {
                sum += img[i];
                if (img[i] > max_gray) max_gray = img[i];
            }
            shared_data.debug_image_max_gray = max_gray;
            shared_data.debug_image_avg_gray = sum / total_pixels;

            // 台阶检测
            uint16_t step_row = 0;
            uint8_t detected = detect_step_roi(img, MT9V03X_W, MT9V03X_H,
                                              &step_row,
                                              &shared_data.step_max_edges,
                                              &shared_data.step_density_x100);
            shared_data.step_detected = detected;
            shared_data.step_row = step_row;

            // 如果检测到台阶，发送 JUMP 命令
            if (detected)
            {
                shared_data.cmd_to_cm71 = CMD_JUMP;
                shared_data.cmd_ready = 1;
                SCB_CleanDCache_by_Addr((uint32_t *)&shared_data.cmd_ready, sizeof(uint32_t));
                printf("JUMP!\r\n");
            }

            // 批量 Clean 调试字段（6个字段）
            SCB_CleanDCache_by_Addr((uint32_t *)&shared_data.debug_image_max_gray, 6 * sizeof(uint32_t));
        }
    }
}