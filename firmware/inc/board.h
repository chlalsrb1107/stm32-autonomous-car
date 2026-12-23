/* Car carrier board Rev C  <->  Mango M32 (STM32F103RBT6, HSE 12 MHz) pin map.
 * Source: docs/circuit_notes.md (Mango J2 = car J1, Mango J3 = car J2). */
#ifndef BOARD_H
#define BOARD_H
#include "regs.h"

#define HSE_HZ        12000000u
#define SYSCLK_HZ     72000000u           /* HSE 12 MHz x PLL 6 */
#define APB1_HZ       36000000u

/* Mango on-board LEDs: cathode on the pin, anode via resistor to 3.3 V -> LOW = ON */
#define LED1_PORT GPIOB
#define LED1_PIN  9
#define LED2_PORT GPIOB
#define LED2_PIN  8
#define LED3_PORT GPIOB
#define LED3_PIN  5
/* Mango buttons: pressed = HIGH (external pull-down) */
#define BTN_WKUP_PORT GPIOA   /* SW3: STOP */
#define BTN_WKUP_PIN  0
#define BTN_USER_PORT GPIOA   /* SW4: GO */
#define BTN_USER_PIN  1

/* I2C1 shared bus: MPU6500 0x68, TF-Luna 0x10, VL53L0X 0x29 (re-addressed at boot) */
#define I2C_SCL_PORT GPIOB
#define I2C_SCL_PIN  6
#define I2C_SDA_PORT GPIOB
#define I2C_SDA_PIN  7
#define I2C_HZ       400000u

/* Side ToF sockets J4 (left) / J5 (right): XSHUT has 1k pull-down on the car board -> sensor off until we drive HIGH */
#define XSHUT_L_PORT GPIOC
#define XSHUT_L_PIN  10
#define XSHUT_R_PORT GPIOC
#define XSHUT_R_PIN  11
#define TOFL_INT_PORT GPIOC
#define TOFL_INT_PIN  12
#define TOFR_INT_PORT GPIOD
#define TOFR_INT_PIN  2
/* Front socket J3 (TF-Luna, I2C mode = JP2 shorted) */
#define LIDAR_DRDY_PORT GPIOB
#define LIDAR_DRDY_PIN  1
#define IMU_INT_PORT GPIOB
#define IMU_INT_PIN  0

/* TB6612FNG: A = left pair (J6 FL + J7 RL), B = right pair (J8 FR + J9 RR) */
#define PWMA_PORT GPIOA   /* TIM3_CH1 */
#define PWMA_PIN  6
#define PWMB_PORT GPIOA   /* TIM3_CH2 */
#define PWMB_PIN  7
#define AIN1_PORT GPIOB
#define AIN1_PIN  12
#define AIN2_PORT GPIOB
#define AIN2_PIN  13
#define BIN1_PORT GPIOB
#define BIN1_PIN  14
#define BIN2_PORT GPIOB
#define BIN2_PIN  15
#define STBY_PORT GPIOC   /* 10k pull-down on board: driver off during reset */
#define STBY_PIN  9

/* Battery: VBAT_SW -> 100k (R6) -> PA4 -> 47k (R7, built with 47k instead of 33k) -> GND */
#define VBAT_ADC_CH   4
#define VBAT_DIVIDER  (147.0f / 47.0f)

/* Bluetooth J12 (HC-05/06, optional): USART3 PB10 TX -> module RXD, PB11 RX <- module TXD */
#define BT_BAUD       9600u

/* I2C addresses (7-bit) */
#define ADDR_MPU6500   0x68
#define ADDR_LUNA_F    0x10
#define ADDR_VL53_DEF  0x29
#define ADDR_VL53_L    0x30
#define ADDR_VL53_R    0x31
#endif
