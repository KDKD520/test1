// shared_memory.h
#ifndef __SHARED_MEMORY_H
#define __SHARED_MEMORY_H

#include "zf_common_typedef.h"
#include "zf_device_mt9v03x.h"

typedef struct {
    volatile uint32_t cm70_ready;
    volatile uint32_t heartbeat;
    volatile uint32_t frame_ready;
    volatile uint32_t cmd_to_cm71;
    volatile uint32_t cmd_ready;

    // 图像整体调试信息
    volatile uint32_t debug_image_max_gray;
    volatile uint32_t debug_image_avg_gray;

    // 台阶检测调试信息（新增）
    volatile uint32_t step_detected;      // 0或1
    volatile uint32_t step_row;           // 检测到的行号
    volatile uint32_t step_max_edges;     // 该行边缘点数
    volatile uint32_t step_density_x100;  // 密度 * 100（例如 65 表示 0.65）

    // 图像数据 (MT9V03X_H * MT9V03X_W 字节，向上取整为 4 字节倍数)
    volatile uint32_t image_dwords[(MT9V03X_H * MT9V03X_W + 3) / 4];
} shared_mem_t;

uint8_t wait_cm70_ready(void);
void process_and_display_frame(void);
void handle_shared_frame(void);
void force_display_frame(void);

#endif