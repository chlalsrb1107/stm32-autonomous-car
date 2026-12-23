/* Minimal STM32F103 register map (CMSIS-compatible names).
 * Build with -DUSE_CMSIS to use ST's stm32f1xx.h instead (e.g. inside an STM32CubeIDE project).
 * Build with -DHOST_TEST to compile on a PC (peripherals become RAM structs, nothing touches hardware). */
#ifndef REGS_H
#define REGS_H
#include <stdint.h>

#if defined(USE_CMSIS)
#include "stm32f1xx.h"
#else
#define __IO volatile
typedef struct { __IO uint32_t CRL, CRH, IDR, ODR, BSRR, BRR, LCKR; } GPIO_TypeDef;
typedef struct { __IO uint32_t CR, CFGR, CIR, APB2RSTR, APB1RSTR, AHBENR, APB2ENR, APB1ENR, BDCR, CSR; } RCC_TypeDef;
typedef struct { __IO uint32_t ACR, KEYR, OPTKEYR, SR, CR, AR, RESERVED, OBR, WRPR; } FLASH_TypeDef;
typedef struct { __IO uint32_t SR, DR, BRR, CR1, CR2, CR3, GTPR; } USART_TypeDef;
typedef struct { __IO uint32_t CR1, CR2, OAR1, OAR2, DR, SR1, SR2, CCR, TRISE; } I2C_TypeDef;
typedef struct { __IO uint32_t CR1, CR2, SMCR, DIER, SR, EGR, CCMR1, CCMR2, CCER, CNT, PSC, ARR, RCR, CCR1, CCR2, CCR3, CCR4, BDTR, DCR, DMAR; } TIM_TypeDef;
typedef struct { __IO uint32_t SR, CR1, CR2, SMPR1, SMPR2, JOFR1, JOFR2, JOFR3, JOFR4, HTR, LTR, SQR1, SQR2, SQR3, JSQR, JDR1, JDR2, JDR3, JDR4, DR; } ADC_TypeDef;
typedef struct { __IO uint32_t EVCR, MAPR, EXTICR[4], RESERVED0, MAPR2; } AFIO_TypeDef;
typedef struct { __IO uint32_t CTRL, LOAD, VAL, CALIB; } SysTick_Type;

#if defined(HOST_TEST)
extern GPIO_TypeDef hGPIOA, hGPIOB, hGPIOC, hGPIOD; extern RCC_TypeDef hRCC; extern FLASH_TypeDef hFLASH; extern USART_TypeDef hUSART3;
extern I2C_TypeDef hI2C1; extern TIM_TypeDef hTIM3; extern ADC_TypeDef hADC1; extern AFIO_TypeDef hAFIO; extern SysTick_Type hSysTick; extern uint32_t hNVIC_ISER[8];
#define GPIOA (&hGPIOA)
#define GPIOB (&hGPIOB)
#define GPIOC (&hGPIOC)
#define GPIOD (&hGPIOD)
#define RCC (&hRCC)
#define FLASH (&hFLASH)
#define USART3 (&hUSART3)
#define I2C1 (&hI2C1)
#define TIM3 (&hTIM3)
#define ADC1 (&hADC1)
#define AFIO (&hAFIO)
#define SysTick (&hSysTick)
#define NVIC_ISER hNVIC_ISER
#define __disable_irq() ((void)0)
#define __enable_irq() ((void)0)
#else
#define PERIPH(t, a) ((t *)(a))
#define GPIOA PERIPH(GPIO_TypeDef, 0x40010800u)
#define GPIOB PERIPH(GPIO_TypeDef, 0x40010C00u)
#define GPIOC PERIPH(GPIO_TypeDef, 0x40011000u)
#define GPIOD PERIPH(GPIO_TypeDef, 0x40011400u)
#define AFIO PERIPH(AFIO_TypeDef, 0x40010000u)
#define RCC PERIPH(RCC_TypeDef, 0x40021000u)
#define FLASH PERIPH(FLASH_TypeDef, 0x40022000u)
#define USART3 PERIPH(USART_TypeDef, 0x40004800u)
#define I2C1 PERIPH(I2C_TypeDef, 0x40005400u)
#define TIM3 PERIPH(TIM_TypeDef, 0x40000400u)
#define ADC1 PERIPH(ADC_TypeDef, 0x40012400u)
#define SysTick PERIPH(SysTick_Type, 0xE000E010u)
#define NVIC_ISER ((volatile uint32_t *)0xE000E100u)
#define __disable_irq() __asm volatile("cpsid i" ::: "memory")
#define __enable_irq() __asm volatile("cpsie i" ::: "memory")
#endif
#endif /* USE_CMSIS */

#ifdef USE_CMSIS
#define NVIC_ISER (NVIC->ISER)
#endif
#define USART3_IRQn_NUM 39
#endif
