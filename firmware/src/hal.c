#include "hal.h"
#include <stdarg.h>

/* ---------------- clock + tick */
static volatile uint32_t g_ms;
void SysTick_Handler(void) { g_ms++; }
/* CubeIDE startup code may call SystemInit before main; clocks are set in hal_init instead */
void SystemInit(void) { }
uint32_t millis(void) {
#ifdef HOST_TEST
  return g_ms++;            /* host build: time advances on every call so waits terminate */
#else
  return g_ms;
#endif
}
void delay_ms(uint32_t ms) { uint32_t t0 = millis(); while ((uint32_t)(millis() - t0) < ms) { } }

void clock_init(void) {
  RCC->CR |= 1u << 16;                                   /* HSEON */
  for (uint32_t i = 0; !(RCC->CR & (1u << 17)) && i < 500000u; i++) { }   /* HSERDY */
  FLASH->ACR = (1u << 4) | 2u;                           /* prefetch, 2 wait states for 72 MHz */
  RCC->CFGR = (1u << 16)          /* PLLSRC = HSE (12 MHz) */
            | (4u << 18)          /* PLLMUL = x6 -> 72 MHz */
            | (4u << 8)           /* PPRE1 = /2 -> APB1 36 MHz */
            | (2u << 14);         /* ADCPRE = /6 -> 12 MHz */
  RCC->CR |= 1u << 24;                                   /* PLLON */
  for (uint32_t i = 0; !(RCC->CR & (1u << 25)) && i < 500000u; i++) { }
  RCC->CFGR |= 2u;                                       /* SW = PLL */
  for (uint32_t i = 0; ((RCC->CFGR >> 2) & 3u) != 2u && i < 500000u; i++) { }
  RCC->APB2ENR |= (1u << 0) | (1u << 2) | (1u << 3) | (1u << 4) | (1u << 5);   /* AFIO, GPIOA..D */
  SysTick->LOAD = SYSCLK_HZ / 1000u - 1u; SysTick->VAL = 0; SysTick->CTRL = 7u;
}

void gpio_mode(GPIO_TypeDef *p, int pin, uint32_t mode) {
  volatile uint32_t *cr = pin < 8 ? &p->CRL : &p->CRH; int sh = (pin & 7) * 4;
  *cr = (*cr & ~(0xFu << sh)) | (mode << sh);
}
void gpio_pull(GPIO_TypeDef *p, int pin, bool up) { gpio_mode(p, pin, GM_IN_PULL); gpio_write(p, pin, up); }

/* ---------------- USART3 (Bluetooth J12, optional: without a module the bytes simply go nowhere) */
static volatile char rxbuf[128];
static volatile uint8_t rxh, rxt;
static volatile char txbuf[512];                          /* 9600 bps = ~1 ms per byte: never block the 10 ms control loop */
static volatile uint16_t txh, txt;
void USART3_IRQHandler(void) {
  uint32_t sr = USART3->SR;
  if (sr & (1u << 5)) { char c = (char)USART3->DR; uint8_t n = (uint8_t)((rxh + 1) & 127); if (n != rxt) { rxbuf[rxh] = c; rxh = n; } }
  else if (sr & (1u << 3)) (void)USART3->DR;             /* overrun: clear */
  if ((sr & (1u << 7)) && (USART3->CR1 & (1u << 7))) {   /* TXE with TXEIE */
    if (txt != txh) { USART3->DR = (uint8_t)txbuf[txt]; txt = (uint16_t)((txt + 1) & 511); }
    else USART3->CR1 &= ~(1u << 7);
  }
}
void uart_init(uint32_t baud) {
  RCC->APB1ENR |= 1u << 18;
  gpio_mode(GPIOB, 10, GM_AF_PP); gpio_pull(GPIOB, 11, true);   /* RX pulled up so an empty socket reads idle */
  USART3->BRR = (APB1_HZ + baud / 2) / baud;
  USART3->CR1 = (1u << 13) | (1u << 5) | (1u << 3) | (1u << 2);   /* UE RXNEIE TE RE */
  NVIC_ISER[USART3_IRQn_NUM / 32] = 1u << (USART3_IRQn_NUM % 32);
}
void uart_putc(char c) {
  uint16_t n = (uint16_t)((txh + 1) & 511);
  if (n == txt) return;                                   /* buffer full: drop (telemetry is best effort) */
  txbuf[txh] = c; txh = n;
  USART3->CR1 |= 1u << 7;                                 /* TXEIE: the interrupt drains the buffer */
}
void uart_puts(const char *s) { while (*s) uart_putc(*s++); }
static void put_u(uint32_t v, uint32_t base) { char b[11]; int i = 0; do { uint32_t d = v % base; b[i++] = (char)(d < 10 ? '0' + d : 'a' + d - 10); v /= base; } while (v); while (i) uart_putc(b[--i]); }
void uart_printf(const char *f, ...) {
  va_list ap; va_start(ap, f);
  for (; *f; f++) {
    if (*f != '%') { uart_putc(*f); continue; }
    switch (*++f) {
      case 'd': { int v = va_arg(ap, int); if (v < 0) { uart_putc('-'); v = -v; } put_u((uint32_t)v, 10); break; }
      case 'u': put_u(va_arg(ap, unsigned), 10); break;
      case 'x': put_u(va_arg(ap, unsigned), 16); break;
      case 's': uart_puts(va_arg(ap, const char *)); break;
      case 'c': uart_putc((char)va_arg(ap, int)); break;
      case 'f': { double v = va_arg(ap, double); if (v < 0) { uart_putc('-'); v = -v; } uint32_t ip = (uint32_t)v; uint32_t fr = (uint32_t)((v - ip) * 100 + 0.5);
                  if (fr >= 100) { ip++; fr -= 100; } put_u(ip, 10); uart_putc('.'); uart_putc((char)('0' + fr / 10)); uart_putc((char)('0' + fr % 10)); break; }
      case '%': uart_putc('%'); break;
      default: break;
    }
  }
  va_end(ap);
}
bool uart_getline(char *buf, int max) {
  static char line[64]; static int n;
  while (rxt != rxh) {
    char c = rxbuf[rxt]; rxt = (uint8_t)((rxt + 1) & 127);
    if (c == '\r' || c == '\n') { if (n) { int k = n < max - 1 ? n : max - 1; for (int i = 0; i < k; i++) buf[i] = line[i]; buf[k] = 0; n = 0; return true; } }
    else if (n < (int)sizeof line) line[n++] = c;
  }
  return false;
}

/* ---------------- I2C1 master, polling with timeouts (RM0008 / AN2824 sequences for N=1, N=2, N>2) */
uint32_t i2c_errors;
/* failure diagnostics: source line of the step that failed + I2C status at that moment */
uint16_t i2c_fail_line[6]; uint32_t i2c_fail_cnt[6]; uint16_t i2c_last_sr1, i2c_last_sr2;
void i2c_note(int line) {
  i2c_last_sr1 = (uint16_t)I2C1->SR1; i2c_last_sr2 = (uint16_t)I2C1->SR2;
  for (int i = 0; i < 6; i++) { if (i2c_fail_line[i] == line || i2c_fail_line[i] == 0) { i2c_fail_line[i] = (uint16_t)line; i2c_fail_cnt[i]++; return; } }
}
#define I2C_TO 5u   /* ms */
#ifdef HOST_TEST
#define WAITF(cond) do { if (0) goto fail; } while (0)
#else
#define WAITF(cond) do { uint32_t _t = millis(); while (!(cond)) { if ((uint32_t)(millis() - _t) > I2C_TO) { i2c_note(__LINE__); goto fail; } } } while (0)
#endif
static uint32_t g_i2c_hz = 400000u;
void i2c_init(uint32_t hz) {
  g_i2c_hz = hz;
  RCC->APB1ENR |= 1u << 21;
  gpio_mode(GPIOB, 6, GM_AF_OD); gpio_mode(GPIOB, 7, GM_AF_OD);
  I2C1->CR1 = 1u << 15; I2C1->CR1 = 0;                   /* software reset */
  I2C1->CR2 = APB1_HZ / 1000000u;
  if (hz > 100000u) { I2C1->CCR = (1u << 15) | (APB1_HZ / (3u * hz)); I2C1->TRISE = APB1_HZ / 1000000u * 300u / 1000u + 1u; }
  else { I2C1->CCR = APB1_HZ / (2u * hz); I2C1->TRISE = APB1_HZ / 1000000u + 1u; }
  I2C1->CR1 = 1u;                                         /* PE */
}
static void dly(void) { for (volatile int d = 0; d < 200; d++) { } }
void i2c_recover(void) {                                  /* clock out a stuck slave: 9 SCL pulses + STOP */
  gpio_mode(GPIOB, 6, GM_OUT_OD); gpio_mode(GPIOB, 7, GM_OUT_OD);
  gpio_write(GPIOB, 7, 1);
  for (int i = 0; i < 9; i++) { gpio_write(GPIOB, 6, 0); dly(); gpio_write(GPIOB, 6, 1); dly(); }
  gpio_write(GPIOB, 7, 0); dly(); gpio_write(GPIOB, 7, 1); dly();
  i2c_init(g_i2c_hz);
}
static bool start_addr(uint8_t a8) {
  I2C1->CR1 |= 1u << 8;                                   /* START */
  WAITF(I2C1->SR1 & 1u);                                  /* SB */
  I2C1->DR = a8;
  WAITF(I2C1->SR1 & ((1u << 1) | (1u << 10)));            /* ADDR or AF */
  if (I2C1->SR1 & (1u << 10)) { i2c_note(1); I2C1->SR1 &= ~(1u << 10); I2C1->CR1 |= 1u << 9; return false; }   /* line 1 = address NACK */
  return true;
fail:
  return false;
}
bool i2c_write(uint8_t addr, uint8_t reg, const uint8_t *d, int n) {
  WAITF(!(I2C1->SR2 & (1u << 1)));                        /* not BUSY */
  if (!start_addr((uint8_t)(addr << 1))) goto fail;
  (void)I2C1->SR2;                                        /* clear ADDR */
  WAITF(I2C1->SR1 & (1u << 7)); I2C1->DR = reg;
  for (int i = 0; i < n; i++) { WAITF(I2C1->SR1 & (1u << 7)); I2C1->DR = d[i]; }
  WAITF(I2C1->SR1 & (1u << 2));                           /* BTF */
  I2C1->CR1 |= 1u << 9;                                   /* STOP */
  return true;
fail:
  I2C1->CR1 |= 1u << 9; i2c_errors++; if (I2C1->SR2 & (1u << 1)) i2c_recover(); return false;
}
bool i2c_read(uint8_t addr, uint8_t reg, uint8_t *d, int n) {
  WAITF(!(I2C1->SR2 & (1u << 1)));
  if (!start_addr((uint8_t)(addr << 1))) goto fail;
  (void)I2C1->SR2;
  WAITF(I2C1->SR1 & (1u << 7)); I2C1->DR = reg;
  WAITF(I2C1->SR1 & (1u << 2));                           /* BTF before the repeated start */
  if (n == 1) {
    I2C1->CR1 &= ~(1u << 10);                             /* NACK the only byte */
    if (!start_addr((uint8_t)((addr << 1) | 1u))) goto fail;
    __disable_irq(); (void)I2C1->SR2; I2C1->CR1 |= 1u << 9; __enable_irq();
    WAITF(I2C1->SR1 & (1u << 6)); d[0] = (uint8_t)I2C1->DR;
  } else if (n == 2) {
    I2C1->CR1 |= (1u << 11) | (1u << 10);                 /* POS + ACK */
    if (!start_addr((uint8_t)((addr << 1) | 1u))) goto fail;
    __disable_irq(); (void)I2C1->SR2; I2C1->CR1 &= ~(1u << 10); __enable_irq();
    WAITF(I2C1->SR1 & (1u << 2));
    __disable_irq(); I2C1->CR1 |= 1u << 9; d[0] = (uint8_t)I2C1->DR; __enable_irq();
    d[1] = (uint8_t)I2C1->DR; I2C1->CR1 &= ~(1u << 11);
  } else {
    I2C1->CR1 |= 1u << 10;                                /* ACK */
    if (!start_addr((uint8_t)((addr << 1) | 1u))) goto fail;
    (void)I2C1->SR2;
    int i = 0;
    while (n - i > 3) { WAITF(I2C1->SR1 & (1u << 6)); d[i++] = (uint8_t)I2C1->DR; }
    WAITF(I2C1->SR1 & (1u << 2));                         /* byte N-2 in DR, N-1 in shift register */
    I2C1->CR1 &= ~(1u << 10);
    __disable_irq(); d[i++] = (uint8_t)I2C1->DR; I2C1->CR1 |= 1u << 9; __enable_irq();
    WAITF(I2C1->SR1 & (1u << 6)); d[i++] = (uint8_t)I2C1->DR;
    WAITF(I2C1->SR1 & (1u << 6)); d[i++] = (uint8_t)I2C1->DR;
  }
  I2C1->CR1 |= 1u << 10;                                  /* re-arm ACK */
  return true;
fail:
  I2C1->CR1 |= 1u << 9; I2C1->CR1 &= ~(1u << 11); i2c_errors++; if (I2C1->SR2 & (1u << 1)) i2c_recover(); return false;
}
bool i2c_w8(uint8_t a, uint8_t r, uint8_t v) { return i2c_write(a, r, &v, 1); }
uint8_t i2c_r8(uint8_t a, uint8_t r) { uint8_t v = 0; i2c_read(a, r, &v, 1); return v; }
bool i2c_w16(uint8_t a, uint8_t r, uint16_t v) { uint8_t b[2] = { (uint8_t)(v >> 8), (uint8_t)v }; return i2c_write(a, r, b, 2); }
uint16_t i2c_r16(uint8_t a, uint8_t r) { uint8_t b[2] = { 0, 0 }; i2c_read(a, r, b, 2); return (uint16_t)((b[0] << 8) | b[1]); }
bool i2c_probe(uint8_t addr) {
  WAITF(!(I2C1->SR2 & (1u << 1)));
  if (!start_addr((uint8_t)(addr << 1))) return false;
  (void)I2C1->SR2; I2C1->CR1 |= 1u << 9;
  return true;
fail:
  I2C1->CR1 |= 1u << 9; return false;
}

/* ---------------- TIM3 PWM 20 kHz on PA6 (CH1, left pair) / PA7 (CH2, right pair) */
void pwm_init(void) {
  RCC->APB1ENR |= 1u << 1;
  gpio_mode(GPIOA, 6, GM_AF_PP); gpio_mode(GPIOA, 7, GM_AF_PP);
  TIM3->PSC = 0; TIM3->ARR = 3599;                        /* 72 MHz / 3600 = 20 kHz (TB6612 max 100 kHz) */
  TIM3->CCMR1 = (6u << 4) | (1u << 3) | (6u << 12) | (1u << 11);   /* PWM mode 1 + preload, CH1 and CH2 */
  TIM3->CCER = (1u << 0) | (1u << 4);
  TIM3->CCR1 = 0; TIM3->CCR2 = 0;
  TIM3->EGR = 1u; TIM3->CR1 = (1u << 7) | 1u;
}
void pwm_set(int ch, uint16_t pm) { if (pm > 1000) pm = 1000; uint32_t v = (uint32_t)pm * 3600u / 1000u; if (ch == 0) TIM3->CCR1 = v; else TIM3->CCR2 = v; }

/* ---------------- ADC1 single conversion */
void adc_init(void) {
  RCC->APB2ENR |= 1u << 9;
  gpio_mode(GPIOA, 4, GM_ANALOG);
  ADC1->SMPR2 = 7u << (3 * VBAT_ADC_CH);                  /* 239.5 cycles (high-impedance divider) */
  ADC1->CR2 = 1u; delay_ms(1);                            /* ADON, wait tSTAB */
  ADC1->CR2 |= 1u << 3;                                   /* RSTCAL */
#ifndef HOST_TEST
  for (uint32_t i = 0; (ADC1->CR2 & (1u << 3)) && i < 100000u; i++) { }
#endif
  ADC1->CR2 |= 1u << 2;                                   /* CAL */
#ifndef HOST_TEST
  for (uint32_t i = 0; (ADC1->CR2 & (1u << 2)) && i < 100000u; i++) { }
#endif
}
uint16_t adc_read(int ch) {
  ADC1->SQR3 = (uint32_t)ch; ADC1->CR2 |= 1u;             /* writing ADON again starts a conversion */
#ifndef HOST_TEST
  for (uint32_t i = 0; !(ADC1->SR & (1u << 1)) && i < 100000u; i++) { }
#endif
  return (uint16_t)ADC1->DR;
}
