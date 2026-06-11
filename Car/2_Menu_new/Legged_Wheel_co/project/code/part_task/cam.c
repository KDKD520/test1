// cam.c
#include "cam.h"
#include <string.h>
#include <math.h>

/**
 * @brief 台阶检测（水平边缘检测）
 */
uint8_t detect_step_roi(uint8_t *gray, uint16_t width, uint16_t height, 
                        uint16_t *step_y,
                        volatile uint32_t *p_max_edges,
                        volatile uint32_t *p_density_x100)
{
    // ========== 室外台阶参数 ==========
//1.划定的检测框大小
//（1）起点
    #define ROI_START_RATIO  0.75f    // 下方40%区域的上20%起点
//（2）终点
    #define ROI_END_RATIO    0.999f   // 图像最底部（保护后为 height-2）

    //2. 边缘敏感阈值，当边缘的灰度值差超过这个值时，认为灰度值突变，找到台阶
    #define GRADIENT_THRESH  40       // Sobel 水平梯度阈值

    //3. 边缘密度阈值，当该行的边缘点数超过这个值时，认为是台阶
     #define EDGE_DENSITY_MIN 0.5f     // 该行 80% 以上像素为强水平边缘

    uint16 hist[MT9V03X_H] = {0};

    // 1. 计算搜索范围
    uint16 y_start = (uint16)(height * ROI_START_RATIO);
    uint16 y_end   = (uint16)(height * ROI_END_RATIO);
    if (y_end >= height) y_end = height - 1;
    if (y_start >= y_end) y_start = y_end - 1;
    if (y_start < 1) y_start = 1;
    if (y_end > height - 2) y_end = height - 2;

    // 2. 计算垂直梯度 (Sobel Y) —— 检测水平边缘
    for (uint16_t y = y_start; y <= y_end; y++)
    {
        for (uint16_t x = 1; x < width - 1; x++)
        {
            int gy = (gray[(y+1)*width + (x-1)] + 2*gray[(y+1)*width + x] + gray[(y+1)*width + (x+1)])
                   - (gray[(y-1)*width + (x-1)] + 2*gray[(y-1)*width + x] + gray[(y-1)*width + (x+1)]);
            if (abs(gy) > GRADIENT_THRESH)
            {
                hist[y]++;
            }
        }
    }

    // 3. 寻找边缘最密集的行
    uint16_t max_count = 0;
    uint16_t best_row = y_start;
    for (uint16_t y = y_start; y <= y_end; y++)
    {
        if (hist[y] > max_count)
        {
            max_count = hist[y];
            best_row = y;
        }
    }

    // 4. 计算密度并输出调试数据
    float density = (float)max_count / width;
    if (p_max_edges) *p_max_edges = max_count;
    if (p_density_x100) *p_density_x100 = (uint32_t)(density * 100);

    // 5. 判断是否触发
    if (density >= EDGE_DENSITY_MIN)
    {
        *step_y = best_row;
        return 1;
    }
    return 0;
}