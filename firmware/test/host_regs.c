/* Fake peripherals so the firmware compiles and starts on a PC (make test). Nothing here touches hardware. */
#include "regs.h"
GPIO_TypeDef hGPIOA, hGPIOB, hGPIOC, hGPIOD; RCC_TypeDef hRCC; FLASH_TypeDef hFLASH; USART_TypeDef hUSART3;
I2C_TypeDef hI2C1; TIM_TypeDef hTIM3; ADC_TypeDef hADC1; AFIO_TypeDef hAFIO; SysTick_Type hSysTick; uint32_t hNVIC_ISER[8];
