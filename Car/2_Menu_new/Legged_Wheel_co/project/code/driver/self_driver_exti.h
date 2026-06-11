#ifndef __SELF_DRIVER_EXTI_H
#define __SELF_DRIVER_EXTI_H

#include "stdint.h"
#include "self_driver_gpio.h"

typedef enum  // 枚举触发方式
{
    exti_trigger_rising 	=  1 << 0,                                                	// 上升沿触发模式
    exti_trigger_falling 	=  1 << 1,                                            		// 下降沿触发模式
    exti_trigger_both		= (exti_trigger_rising | exti_trigger_falling),         	    // 双边沿触发模式
}exti_trigger_e;


//====================================================EXIT 基础函数====================================================
uint8_t self_exti_flag_get(gpio_pin_e exti_pin);
void self_exti_init (gpio_pin_e exti_pin, exti_trigger_e trigger);
void self_exti_init_bias (gpio_pin_e exti_pin, exti_trigger_e trigger, uint8_t dat);
//====================================================EXIT 基础函数====================================================

//====================================================GPIO 快捷函数====================================================
#define     get_port(pin)               ((volatile stc_GPIO_PRT_t*) &GPIO->PRT[(((uint8)pin) >> 3U)])
#define     get_port_in_addr(pin)       ((uint32)(((uint8)(((uint8)pin) >> 3U)) * 0x80) + 0x40310000UL + 0x10)  // port * 单组引脚内存 + GPIO寄存器起始地址 + GPIO_IN寄存器偏移地址
#define     get_port_out_addr(pin)      ((uint32)(((uint8)(((uint8)pin) >> 3U)) * 0x80) + 0x40310000UL)		// port * 单组引脚内存 + GPIO寄存器起始地址 + GPIO_IN寄存器偏移地址





#endif