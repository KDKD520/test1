// cam.h
#ifndef _CAM_H_
#define _CAM_H_

#include "zf_common_typedef.h"
#include "zf_device_mt9v03x.h"

typedef struct {
    uint8_t cone_detected;
    uint16_t cone_x, cone_y;
    uint8_t step_detected;
    uint16_t step_y;
    uint8_t box_detected;
    uint16_t box_left, box_top, box_right, box_bottom;
} CameraResult;

// 修改后的台阶检测函数，增加 p_max_edges 和 p_density_x100 输出
uint8_t detect_step_roi(uint8_t *gray, uint16_t width, uint16_t height, 
                        uint16_t *step_y, 
                        volatile uint32_t *p_max_edges, 
                        volatile uint32_t *p_density_x100);

#endif /* _CAM_H_ */