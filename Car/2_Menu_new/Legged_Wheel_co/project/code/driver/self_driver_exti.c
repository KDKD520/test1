#include "self_driver_exti.h"

#include "sysint/cy_sysint.h"
#include "gpio/cy_gpio.h"

#define EXTI_USE_ISR    CPUIntIdx7_IRQn
void gpio_0_exti_isr();
void gpio_1_exti_isr();
void gpio_2_exti_isr();
void gpio_3_exti_isr();
void gpio_4_exti_isr();
void gpio_5_exti_isr();
void gpio_6_exti_isr();
void gpio_7_exti_isr();
void gpio_8_exti_isr();
void gpio_9_exti_isr();
void gpio_10_exti_isr();
void gpio_11_exti_isr();
void gpio_12_exti_isr();
void gpio_13_exti_isr();
void gpio_14_exti_isr();
void gpio_15_exti_isr();
void gpio_16_exti_isr();
void gpio_17_exti_isr();
void gpio_18_exti_isr();
void gpio_19_exti_isr();
void gpio_20_exti_isr();
void gpio_21_exti_isr();
void gpio_22_exti_isr();
void gpio_23_exti_isr();

void (*self_exti_isr_func[24])() = {gpio_0_exti_isr, gpio_1_exti_isr, gpio_2_exti_isr, gpio_3_exti_isr, gpio_4_exti_isr, gpio_5_exti_isr, gpio_6_exti_isr, gpio_7_exti_isr, 
                                gpio_8_exti_isr, gpio_9_exti_isr, gpio_10_exti_isr, gpio_11_exti_isr, gpio_12_exti_isr, gpio_13_exti_isr, gpio_14_exti_isr, gpio_15_exti_isr, 
                                gpio_16_exti_isr, gpio_17_exti_isr, gpio_18_exti_isr, gpio_19_exti_isr, gpio_20_exti_isr, gpio_21_exti_isr, gpio_22_exti_isr, gpio_23_exti_isr};
uint8_t self_exti_flag_get(gpio_pin_e exti_pin)
{
    uint8_t return_data = 0;
    
    if(Cy_GPIO_GetInterruptStatusMasked(get_port(exti_pin), (exti_pin % 8)))
    {
        Cy_GPIO_ClearInterrupt(get_port(exti_pin), (exti_pin % 8));
        return_data =1;
    }
  
    return return_data;
}

void self_exti_init (gpio_pin_e exti_pin, exti_trigger_e trigger)
{
    cy_stc_gpio_pin_config_t    exti_pin_cfg    = {0};
    cy_stc_sysint_irq_t         exti_irq_cfg;
    if(trigger == exti_trigger_rising)  exti_pin_cfg.driveMode = CY_GPIO_DM_PULLDOWN;
    else if(trigger == exti_trigger_falling)  exti_pin_cfg.driveMode = CY_GPIO_DM_PULLUP;
    else if(trigger == exti_trigger_both)   exti_pin_cfg.driveMode = CY_GPIO_DM_HIGHZ;
    exti_pin_cfg.intEdge   = trigger;
    exti_pin_cfg.intMask   = 1ul;
    Cy_GPIO_Pin_Init(get_port(exti_pin), (exti_pin % 8), &exti_pin_cfg);
    
    exti_irq_cfg.sysIntSrc  = (cy_en_intr_t)(ioss_interrupts_gpio_dpslp_0_IRQn + exti_pin / 8);
    exti_irq_cfg.intIdx     = EXTI_USE_ISR;
    exti_irq_cfg.isEnabled  = true;

    do{
        Cy_SysInt_InitIRQ(&exti_irq_cfg);
        Cy_SysInt_SetSystemIrqVector(exti_irq_cfg.sysIntSrc, self_exti_isr_func[exti_pin / 8]);
        NVIC_SetPriority(exti_irq_cfg.intIdx, 3);// "zf_common_interrupt.h"中 interrupt_set_priority(exti_irq_cfg.intIdx, 3); 改写 priority = 3
        NVIC_ClearPendingIRQ(exti_irq_cfg.intIdx);
        NVIC_EnableIRQ(exti_irq_cfg.intIdx);
    }while(0); // "zf_common_interrupt.h"中 interrupt_init(&exti_irq_cfg, self_exti_isr_func[exti_pin / 8], 3); 改写

    
}

/**
 * 简介：self_exti_init_bias (引脚gpio_pin_enum exti_pin, 触发模式exti_trigger_enum trigger, 初始电平uint8 dat)
 * 
 * 
 */
void self_exti_init_bias (gpio_pin_e exti_pin, exti_trigger_e trigger, uint8 dat)
{
    self_exti_init (exti_pin, trigger);

    do{
        if(dat) Cy_GPIO_Set(get_port(exti_pin), (exti_pin % 8));
        else    Cy_GPIO_Clr(get_port(exti_pin), (exti_pin % 8));
    }while(0);  // zf_driver_gpio.h 中 gpio_set_level(exti_pin, dat); 更改
    

}
