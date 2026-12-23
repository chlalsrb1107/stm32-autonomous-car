/* Low-level helpers: clock, 1 ms tick, GPIO, USART3, I2C1, TIM3 PWM, ADC1 (register level, no ST HAL needed) */
#ifndef HAL_H
#define HAL_H
#include <stdint.h>
#include <stdbool.h>
#include "board.h"

/* GPIO CNF/MODE nibbles (STM32F1) */
#define GM_OUT_PP    0x2u   /* push-pull output, 2 MHz */
#define GM_OUT_OD    0x6u   /* open-drain output, 2 MHz */
#define GM_AF_PP     0xBu   /* alternate function push-pull, 50 MHz */
#define GM_AF_OD     0xFu   /* alternate function open-drain, 50 MHz */
#define GM_IN_FLOAT  0x4u
#define GM_IN_PULL   0x8u   /* pull-up/down chosen by ODR */
#define GM_ANALOG    0x0u

void     clock_init(void);              /* 72 MHz from HSE 12 MHz, SysTick 1 ms */
uint32_t millis(void);
void     delay_ms(uint32_t ms);
void     gpio_mode(GPIO_TypeDef *p, int pin, uint32_t mode);
void     gpio_pull(GPIO_TypeDef *p, int pin, bool up);
static inline void gpio_write(GPIO_TypeDef *p, int pin, bool v) { if (v) p->BSRR = 1u << pin; else p->BRR = 1u << pin; }
static inline bool gpio_read(GPIO_TypeDef *p, int pin) { return (p->IDR >> pin) & 1u; }

void     uart_init(uint32_t baud);
void     uart_putc(char c);
void     uart_puts(const char *s);
void     uart_printf(const char *fmt, ...);      /* %d %u %x %s %c %f(2 decimals) */
bool     uart_getline(char *buf, int max);       /* true when a full line (\r or \n) has arrived */

void     i2c_init(uint32_t hz);
bool     i2c_write(uint8_t addr, uint8_t reg, const uint8_t *d, int n);
bool     i2c_read(uint8_t addr, uint8_t reg, uint8_t *d, int n);
bool     i2c_w8(uint8_t addr, uint8_t reg, uint8_t v);
uint8_t  i2c_r8(uint8_t addr, uint8_t reg);
bool     i2c_w16(uint8_t addr, uint8_t reg, uint16_t v);  /* big-endian (VL53L0X) */
uint16_t i2c_r16(uint8_t addr, uint8_t reg);              /* big-endian (VL53L0X) */
bool     i2c_probe(uint8_t addr);
void     i2c_recover(void);
extern uint32_t i2c_errors;
extern uint16_t i2c_fail_line[6]; extern uint32_t i2c_fail_cnt[6]; extern uint16_t i2c_last_sr1, i2c_last_sr2;
void i2c_note(int line);

void     pwm_init(void);                         /* TIM3 CH1/CH2, 20 kHz, 0..1000 */
void     pwm_set(int ch, uint16_t permille);
void     adc_init(void);
uint16_t adc_read(int ch);
#endif
