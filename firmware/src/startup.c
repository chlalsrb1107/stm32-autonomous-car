/* Minimal Cortex-M3 startup for STM32F103RB (GCC). Not needed when building inside STM32CubeIDE/Keil (use their startup file). */
#include <stdint.h>
extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
int main(void);
void Reset_Handler(void);
void Default_Handler(void) { for (;;) { } }
void NMI_Handler(void) __attribute__((weak, alias("Default_Handler")));
void HardFault_Handler(void) __attribute__((weak, alias("Default_Handler")));
void SysTick_Handler(void) __attribute__((weak, alias("Default_Handler")));
void USART3_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));

__attribute__((section(".isr_vector"), used))
void (*const vectors[16 + 60])(void) = {
  (void (*)(void))(&_estack), Reset_Handler, NMI_Handler, HardFault_Handler,
  [11] = Default_Handler,                 /* SVC */
  [14] = Default_Handler,                 /* PendSV */
  [15] = SysTick_Handler,
  [16 + 39] = USART3_IRQHandler,
};
void Reset_Handler(void) {
  uint32_t *s = &_sidata, *d = &_sdata;
  while (d < &_edata) *d++ = *s++;
  for (d = &_sbss; d < &_ebss; ) *d++ = 0;
  main();
  for (;;) { }
}
