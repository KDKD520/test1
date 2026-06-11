
#include "gpio/cy_gpio.h"
#include "zf_driver_gpio.h"
#include "driver/self_driver_gpio.h"





void self_gpio_init (gpio_pin_e pin, gpio_dir_e dir, uint8_t dat, gpio_mode_e pinmode)
{
    cy_stc_gpio_pin_config_t gpio_pin_config = {0};
    
    if(dir == gpi)
    {
        switch(pinmode)
        {
            case gpi_FLOATING_IN:gpio_pin_config.driveMode = CY_GPIO_DM_HIGHZ;	break; // 浮空输入
            case gpi_PULL_DOWN  :gpio_pin_config.driveMode = CY_GPIO_DM_PULLDOWN;       break; // 下拉输入
            default:             gpio_pin_config.driveMode = CY_GPIO_DM_PULLUP;       	break; // 默认为上拉输入
        }
    }
    else
    {
        switch(pinmode)
        {
            case gpo_OPEN_DTAIN :gpio_pin_config.driveMode = CY_GPIO_DM_OD_DRIVESLOW; 		break;// 开漏输出
            default:             gpio_pin_config.driveMode = CY_GPIO_DM_STRONG ;   		break;// 默认为推挽输出
        }
    }
    Cy_GPIO_Pin_Init(get_port(pin), (pin % 8), &gpio_pin_config);
    gpio_set_level((gpio_pin_enum)pin, dat);
}