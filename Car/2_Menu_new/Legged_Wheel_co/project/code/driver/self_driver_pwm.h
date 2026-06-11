#ifndef __SELF_DRIVER_PWM_H
#define __SELF_DRIVER_PWM_H


#include "stdint.h"
#include "self_driver_gpio.h"

typedef enum // Ã¶¾ÙPWMÒý½Å
{
	tcpwm_ch00_p03_1 ,  tcpwm_ch00_p06_1 ,
	tcpwm_ch01_p03_0 ,  tcpwm_ch01_p06_3 ,
	tcpwm_ch02_p06_5 ,	                 
	tcpwm_ch03_p02_4 ,  tcpwm_ch03_p06_7 ,
	tcpwm_ch04_p02_3 ,  tcpwm_ch04_p04_0 ,
	tcpwm_ch05_p02_2 , 	tcpwm_ch05_p04_1 ,
	tcpwm_ch06_p02_1 ,
	tcpwm_ch07_p02_0 , 
	tcpwm_ch09_p05_0 , 
	tcpwm_ch10_p05_1 , 
	tcpwm_ch11_p05_2 ,  tcpwm_ch11_p01_1 ,		
	tcpwm_ch12_p05_3 , 	tcpwm_ch12_p01_0 ,		
	tcpwm_ch13_p05_4 , 	tcpwm_ch13_p00_3 ,			
	tcpwm_ch14_p00_2 , 
	tcpwm_ch15_p07_1 , 
	tcpwm_ch16_p07_3 , 
	tcpwm_ch17_p07_5 ,  tcpwm_ch17_p00_1 , 	
	tcpwm_ch18_p07_7 , 	tcpwm_ch18_p00_0 , 	
	tcpwm_ch19_p08_0 ,	
	tcpwm_ch20_p08_1 ,	
	tcpwm_ch21_p08_2 ,	
	tcpwm_ch22_p08_3 , 	tcpwm_ch22_p23_7 ,	
	tcpwm_ch24_p09_0 ,			 
	tcpwm_ch25_p09_1 , 	tcpwm_ch25_p23_4 ,		
	tcpwm_ch26_p19_1 ,                       
	tcpwm_ch27_p19_2 ,                       
	tcpwm_ch28_p10_0 ,	tcpwm_ch28_p19_3 ,	tcpwm_ch28_p22_6 ,		
	tcpwm_ch29_p10_1 ,	tcpwm_ch29_p19_4 ,	tcpwm_ch29_p22_5 ,		
	tcpwm_ch30_p10_2 ,	tcpwm_ch30_p20_0 ,	tcpwm_ch30_p22_4 ,		
	tcpwm_ch31_p10_3 ,	tcpwm_ch31_p22_3 ,		
	tcpwm_ch32_p10_4 ,	tcpwm_ch32_p22_2 ,		
	tcpwm_ch33_p22_1 ,                       
	tcpwm_ch34_p21_5 ,                       
	tcpwm_ch36_p12_0 ,	tcpwm_ch36_p21_6 ,		
	tcpwm_ch37_p12_1 ,	tcpwm_ch37_p21_5 ,		
	tcpwm_ch38_p12_2 ,	                
	tcpwm_ch39_p12_3 ,	tcpwm_ch39_p21_3 ,		
	tcpwm_ch40_p12_4 ,	tcpwm_ch40_p21_2 ,		
	tcpwm_ch41_p12_5 ,	tcpwm_ch41_p21_1 ,		
	tcpwm_ch42_p21_0 ,	                 
	tcpwm_ch44_p13_1 ,	                 
	tcpwm_ch45_p13_3 ,	                 
	tcpwm_ch46_p13_5 ,	                 
	tcpwm_ch47_p13_7 ,	tcpwm_ch47_p20_3 ,		
	tcpwm_ch48_p14_0 ,	tcpwm_ch48_p20_2 ,	 	
	tcpwm_ch49_p14_1 ,	tcpwm_ch49_p20_1 ,	 	
	tcpwm_ch50_p18_7 , 	                 
	tcpwm_ch51_p18_6 ,	                 
	tcpwm_ch52_p14_4 ,	tcpwm_ch52_p18_5 ,		
	tcpwm_ch53_p14_5 ,	tcpwm_ch53_p18_4 ,		
	tcpwm_ch54_p18_3 ,	                 
	tcpwm_ch55_p18_2 ,	                 
	tcpwm_ch56_p15_0 ,	                 
	tcpwm_ch57_p15_1 ,	tcpwm_ch57_p17_4 ,		
	tcpwm_ch58_p15_2 ,	tcpwm_ch58_p17_3 ,		
	tcpwm_ch59_p15_3 ,	tcpwm_ch59_p17_2 ,	tcpwm_ch59_p11_2 ,		
	tcpwm_ch60_p11_1 ,	tcpwm_ch60_p17_1 ,		
	tcpwm_ch61_p11_0 ,	tcpwm_ch61_p17_0 ,	
	TCPWM_CH_num	 ,
}pwm_channel_e;


uint8_t get_pwm_ch (pwm_channel_e pwm_channel);
gpio_pin_e get_pwm_pin (pwm_channel_e pwm_channel);







#endif