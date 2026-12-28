// Vector table and C runtime start-up.
#include <cstdint>

#include "stm32g4xx.h"

extern "C" {
extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;
extern void (*__init_array_start[])();
extern void (*__init_array_end[])();
int main();

void Reset_Handler() {
  SCB->VTOR = FLASH_BASE;
  __enable_irq();
  SCB->CPACR |= 0xF << 20;  // FPU
  __DSB();
  __ISB();
  for (uint32_t *s = &_sidata, *d = &_sdata; d < &_edata;) *d++ = *s++;
  for (uint32_t* d = &_sbss; d < &_ebss;) *d++ = 0;
  for (auto f = __init_array_start; f < __init_array_end; ++f) (*f)();
  main();
  NVIC_SystemReset();
}
void Fault_Handler() { NVIC_SystemReset(); }
void Default_Handler() {}
void USART2_IRQHandler();
void USB_LP_IRQHandler();
void USB_HP_IRQHandler();
void USBWakeUp_IRQHandler();
}

using Handler = void (*)();
struct Vectors {
  uint32_t* stack;
  Handler core[15];
  Handler irq[102];
};
constexpr Vectors makeVectors() {
  Vectors v{&_estack, {}, {}};
  for (Handler& h : v.core) h = Default_Handler;
  for (Handler& h : v.irq) h = Default_Handler;
  v.core[0] = Reset_Handler;
  for (int i = 1; i <= 5; ++i) v.core[i] = Fault_Handler;  // NMI, hard, memory, bus, usage
  v.irq[USB_HP_IRQn] = USB_HP_IRQHandler;
  v.irq[USB_LP_IRQn] = USB_LP_IRQHandler;
  v.irq[USBWakeUp_IRQn] = USBWakeUp_IRQHandler;
  v.irq[USART2_IRQn] = USART2_IRQHandler;
  return v;
}
extern const Vectors vectors;
__attribute__((section(".isr_vector"), used)) constinit const Vectors vectors = makeVectors();
