/*
 * LED Blink - Mango M32 (STM32F103RBT6)
 *
 * STM32CubeIDE "Empty" 프로젝트의 Src/main.c 를 이 파일 내용으로 통째로 바꾸면 됩니다.
 * HAL/CMSIS 없이 레지스터 주소를 직접 씁니다. 클럭 설정 없음 (기본 HSI 8 MHz).
 *
 * 망고 LED (LOW = 켜짐):  LED1 = PB9,  LED2 = PB8,  LED3 = PB5
 * 동작: LED1 -> LED2 -> LED3 순서로 하나씩 0.3초씩 켜짐 (계속 반복)
 */
#include <stdint.h>

#define REG(addr)    (*(volatile uint32_t *)(addr))

#define RCC_APB2ENR  REG(0x40021018u)   /* 주변장치 클럭 켜기 */
#define GPIOB_CRL    REG(0x40010C00u)   /* PB0~PB7 설정 */
#define GPIOB_CRH    REG(0x40010C04u)   /* PB8~PB15 설정 */
#define GPIOB_BSRR   REG(0x40010C10u)   /* 핀 HIGH(아래 16비트) / LOW(위 16비트) */

#define LED1  9
#define LED2  8
#define LED3  5

static void led_on(int pin)  { GPIOB_BSRR = 1u << (pin + 16); }  /* LOW  = 켜짐 */
static void led_off(int pin) { GPIOB_BSRR = 1u << pin; }         /* HIGH = 꺼짐 */

static void delay_ms(uint32_t ms)
{
    /* HSI 8 MHz 기준 대략 1 ms (정확하지 않아도 됨) */
    for (volatile uint32_t i = 0; i < ms * 800u; i++) { }
}

/* 일부 CubeIDE 시작 코드가 SystemInit 을 부르므로 빈 함수로 둠 */
void SystemInit(void) { }

int main(void)
{
    RCC_APB2ENR |= (1u << 3);                 /* GPIOB 클럭 켜기 (IOPBEN) */

    /* 각 핀 4비트: 0x2 = 출력 2 MHz, 푸시풀 */
    GPIOB_CRL = (GPIOB_CRL & ~(0xFu << (LED3 * 4)))       | (0x2u << (LED3 * 4));
    GPIOB_CRH = (GPIOB_CRH & ~(0xFu << ((LED2 - 8) * 4))) | (0x2u << ((LED2 - 8) * 4));
    GPIOB_CRH = (GPIOB_CRH & ~(0xFu << ((LED1 - 8) * 4))) | (0x2u << ((LED1 - 8) * 4));

    led_off(LED1); led_off(LED2); led_off(LED3);

    const int leds[3] = { LED1, LED2, LED3 };
    for (;;) {
        for (int k = 0; k < 3; k++) {
            led_on(leds[k]);
            delay_ms(300);
            led_off(leds[k]);
        }
    }
}
