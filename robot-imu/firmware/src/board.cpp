#include "board.hpp"

#include <cstring>
#include <initializer_list>

#include "stm32g4xx.h"
#include "tusb.h"

namespace board {
namespace {

constexpr uint32_t kClock = 160000000;
constexpr uint32_t kUartBaud = 921600;
constexpr uint32_t kBootMagic = 0xB007F1A5;
constexpr uint32_t kSettingsPage = 63, kSettingsAddr = FLASH_BASE + kSettingsPage * 2048;

bool hse_failed = false;

enum Mode : uint32_t { kInput = 0, kOutput = 1, kAlt = 2, kAnalog = 3 };
void pin(GPIO_TypeDef* g, int n, Mode mode, int af = 0, uint32_t speed = 0, uint32_t pull = 0) {
  g->OSPEEDR = (g->OSPEEDR & ~(3u << 2 * n)) | speed << 2 * n;
  g->PUPDR = (g->PUPDR & ~(3u << 2 * n)) | pull << 2 * n;
  g->AFR[n / 8] = (g->AFR[n / 8] & ~(15u << 4 * (n % 8))) | static_cast<uint32_t>(af) << 4 * (n % 8);
  g->MODER = (g->MODER & ~(3u << 2 * n)) | mode << 2 * n;
}

struct Pin {
  GPIO_TypeDef* port;
  uint32_t n;
};
const Pin kCs[8] = {{GPIOA, 4}, {GPIOB, 0}, {GPIOB, 1}, {GPIOB, 2}, {GPIOB, 10}, {GPIOB, 11}, {GPIOB, 12}, {GPIOA, 15}};

void clocks() {
  RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
  (void)RCC->APB1ENR1;
  PWR->CR5 &= ~PWR_CR5_R1MODE;  // boost, needed above 150 MHz
  FLASH->ACR = FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_PRFTEN | FLASH_ACR_LATENCY_4WS;
  while ((FLASH->ACR & FLASH_ACR_LATENCY) != FLASH_ACR_LATENCY_4WS) {}

  RCC->CR |= RCC_CR_HSEON;
  for (uint32_t i = 0; !(RCC->CR & RCC_CR_HSERDY); ++i)
    if (i > 400000) {  // about 100 ms on HSI16
      hse_failed = true;
      break;
    }
  // VCO = 4 MHz * 80 = 320 MHz, SYSCLK = 160 MHz; HSI16 / 4 stands in for a dead crystal.
  const uint32_t m = hse_failed ? 4 : 2, src = hse_failed ? 2 : 3;
  RCC->PLLCFGR = src << RCC_PLLCFGR_PLLSRC_Pos | (m - 1) << RCC_PLLCFGR_PLLM_Pos | 80u << RCC_PLLCFGR_PLLN_Pos | RCC_PLLCFGR_PLLREN;
  RCC->CR |= RCC_CR_PLLON;
  while (!(RCC->CR & RCC_CR_PLLRDY)) {}
  RCC->CFGR = RCC_CFGR_HPRE_DIV2;  // step through 80 MHz as the reference manual asks
  RCC->CFGR = RCC_CFGR_HPRE_DIV2 | RCC_CFGR_SW_PLL;
  while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {}
  for (int i = 0; i < 200; ++i) __NOP();
  RCC->CFGR = RCC_CFGR_SW_PLL;

  RCC->CRRCR |= RCC_CRRCR_HSI48ON;  // USB clock, trimmed to the host's start-of-frame
  while (!(RCC->CRRCR & RCC_CRRCR_HSI48RDY)) {}
  RCC->CCIPR = 2u << RCC_CCIPR_FDCANSEL_Pos;  // FDCAN on PCLK1; CLK48 = HSI48

  RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN;
  RCC->APB2ENR |= RCC_APB2ENR_SPI1EN | RCC_APB2ENR_TIM1EN;
  RCC->APB1ENR1 |= RCC_APB1ENR1_SPI2EN | RCC_APB1ENR1_USART2EN | RCC_APB1ENR1_TIM2EN | RCC_APB1ENR1_FDCANEN |
                   RCC_APB1ENR1_USBEN | RCC_APB1ENR1_CRSEN;
  (void)RCC->APB1ENR1;
  CRS->CR |= CRS_CR_AUTOTRIMEN | CRS_CR_CEN;  // reset value already selects USB SOF
}

void spi(SPI_TypeDef* s) {
  s->CR2 = 7u << SPI_CR2_DS_Pos | SPI_CR2_FRXTH;
  s->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_CPOL | SPI_CR1_CPHA | 3u << SPI_CR1_BR_Pos;  // /16
  s->CR1 |= SPI_CR1_SPE;
}

template <int N>
struct Ring {
  volatile uint8_t buf[N];
  volatile uint32_t head = 0, tail = 0;
  uint32_t used() const { return head - tail; }
  void put(uint8_t v) {
    buf[head % N] = v;
    head = head + 1;
  }
  uint8_t get() {
    const uint8_t v = buf[tail % N];
    tail = tail + 1;
    return v;
  }
};
Ring<512> tx;
Ring<128> rx;

}  // namespace

void bootloaderIfRequested() {
  RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN | RCC_APB1ENR1_RTCAPBEN;
  (void)RCC->APB1ENR1;
  PWR->CR1 |= PWR_CR1_DBP;
  while (!(PWR->CR1 & PWR_CR1_DBP)) {}
  if (TAMP->BKP0R != kBootMagic) return;
  TAMP->BKP0R = 0;
  constexpr uint32_t kSystemMemory = 0x1FFF0000;
  RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
  (void)RCC->APB2ENR;
  SYSCFG->MEMRMP = 1;
  SCB->VTOR = kSystemMemory;
  const uint32_t sp = *reinterpret_cast<const uint32_t*>(kSystemMemory);
  const uint32_t pc = *reinterpret_cast<const uint32_t*>(kSystemMemory + 4);
  __asm volatile("msr msp, %0\n bx %1" ::"r"(sp), "r"(pc));
}

void rebootToBootloader() {
  TAMP->BKP0R = kBootMagic;
  __DSB();
  NVIC_SystemReset();
}

void ensureBootOptions() {
  const uint32_t want = (FLASH->OPTR & ~FLASH_OPTR_nSWBOOT0) | FLASH_OPTR_nBOOT0;
  if (FLASH->OPTR == want) {
    // Started by the bootloader's "leave": it may have left the PLL running, so start again from reset.
    if ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_HSI || (RCC->CR & RCC_CR_PLLON)) NVIC_SystemReset();
    return;
  }
  FLASH->KEYR = 0x45670123, FLASH->KEYR = 0xCDEF89AB;
  FLASH->OPTKEYR = 0x08192A3B, FLASH->OPTKEYR = 0x4C5D6E7F;
  while (FLASH->SR & FLASH_SR_BSY) {}
  FLASH->OPTR = want;
  FLASH->CR |= FLASH_CR_OPTSTRT;
  while (FLASH->SR & FLASH_SR_BSY) {}
  FLASH->CR |= FLASH_CR_OBL_LAUNCH;  // resets the chip
}

void init() {
  clocks();
  TIM2->PSC = kClock / 1000000 - 1;
  TIM2->EGR = TIM_EGR_UG;
  TIM2->CR1 = TIM_CR1_CEN;

  for (const Pin& p : kCs) {
    p.port->BSRR = 1u << p.n;
    pin(p.port, static_cast<int>(p.n), kOutput, 0, 1);
  }
  for (int n : {5, 6, 7}) pin(GPIOA, n, kAlt, 5, 1, n == 6 ? 2 : 0);      // MISO pulled down: absent = 0x00
  for (int n : {13, 14, 15}) pin(GPIOB, n, kAlt, 5, 1, n == 14 ? 2 : 0);
  spi(SPI1), spi(SPI2);
  pin(GPIOA, 0, kOutput), pin(GPIOA, 1, kOutput);
  pin(GPIOB, 5, kInput, 0, 0, 1);
  pin(GPIOB, 7, kInput, 0, 0, 2);
  syncOutput(false);

  pin(GPIOA, 2, kAlt, 7, 1), pin(GPIOA, 3, kAlt, 7, 0, 1);
  USART2->BRR = (kClock + kUartBaud / 2) / kUartBaud;
  USART2->CR3 = USART_CR3_OVRDIS;
  USART2->CR1 = USART_CR1_FIFOEN | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE_RXFNEIE | USART_CR1_UE;
  NVIC_SetPriority(USART2_IRQn, 1);
  NVIC_EnableIRQ(USART2_IRQn);
  delayUs(1000);  // button pull-up
}

uint32_t micros() { return TIM2->CNT; }
void delayUs(uint32_t us) {
  const uint32_t t = micros();
  while (micros() - t < us) {}
}
bool hseFailed() { return hse_failed; }

void led(bool status, bool error) { GPIOA->BSRR = (status ? 1u : 1u << 16) | (error ? 2u : 2u << 16); }
bool button() { return !(GPIOB->IDR & 1u << 5); }
bool imuReady() { return GPIOB->IDR & 1u << 7; }

void syncOutput(bool on) {
  if (!on) {
    pin(GPIOA, 8, kAnalog);
    TIM1->CR1 = 0;
    return;
  }
  TIM1->PSC = kClock / 100000 - 1;
  TIM1->ARR = 8000 - 1;  // 100 kHz / 8000 = 12.5 Hz
  TIM1->CCR1 = 4000;
  TIM1->CCMR1 = 6u << TIM_CCMR1_OC1M_Pos;
  TIM1->CCER = TIM_CCER_CC1E;
  TIM1->BDTR = TIM_BDTR_MOE;
  TIM1->EGR = TIM_EGR_UG;
  TIM1->CR1 = TIM_CR1_CEN;
  pin(GPIOA, 8, kAlt, 6);
}

void ImuBus::transfer(int slot, const uint8_t* txd, uint8_t* top, uint8_t* bottom, int n) {
  const Pin cs = kCs[slot];
  cs.port->BSRR = 1u << (cs.n + 16);
  auto dr = [](SPI_TypeDef* s) { return reinterpret_cast<volatile uint8_t*>(&s->DR); };
  int sent = 0;
  for (int got = 0; got < n;) {
    if (sent < n && sent - got < 2) {  // keep one byte queued so the clock runs without gaps
      *dr(SPI1) = txd[sent];
      *dr(SPI2) = txd[sent];
      ++sent;
      if (sent - got < 2 && sent < n) continue;
    }
    while (!(SPI1->SR & SPI_SR_RXNE)) {}
    top[got] = *dr(SPI1);
    while (!(SPI2->SR & SPI_SR_RXNE)) {}
    bottom[got] = *dr(SPI2);
    ++got;
  }
  while ((SPI1->SR | SPI2->SR) & SPI_SR_BSY) {}
  cs.port->BSRR = 1u << cs.n;
}

void uartWrite(const uint8_t* data, int n) {
  if (tx.used() + static_cast<uint32_t>(n) > sizeof tx.buf) return;
  for (int i = 0; i < n; ++i) tx.put(data[i]);
}
void uartPump() {
  while (tx.used() && (USART2->ISR & USART_ISR_TXE_TXFNF)) USART2->TDR = tx.get();
}
int uartRead() { return rx.used() ? rx.get() : -1; }

// ---- FDCAN1, classic CAN 1 Mbit/s: 160 MHz / 8 = 20 tq, sample point 80 % ----
namespace {
volatile uint32_t* canRam(uint32_t byte_offset) { return reinterpret_cast<volatile uint32_t*>(SRAMCAN_BASE + byte_offset); }
constexpr uint32_t kRxFifo0 = 0xB0, kTxFifo = 0x278, kElement = 72, kRamSize = 0x350;
}  // namespace

void canInit(uint16_t accept_id) {
  pin(GPIOB, 8, kAlt, 9, 0, 1), pin(GPIOB, 9, kAlt, 9, 1);
  FDCAN1->CCCR |= FDCAN_CCCR_INIT;
  while (!(FDCAN1->CCCR & FDCAN_CCCR_INIT)) {}
  FDCAN1->CCCR |= FDCAN_CCCR_CCE;
  for (uint32_t i = 0; i < kRamSize; i += 4) *canRam(i) = 0;
  FDCAN1->NBTP = 3u << FDCAN_NBTP_NSJW_Pos | 7u << FDCAN_NBTP_NBRP_Pos | 14u << FDCAN_NBTP_NTSEG1_Pos | 3u << FDCAN_NBTP_NTSEG2_Pos;
  *canRam(0) = 2u << 30 | 1u << 27 | static_cast<uint32_t>(accept_id) << 16 | 0x7FF;  // classic filter, to FIFO 0
  FDCAN1->RXGFC = 1u << FDCAN_RXGFC_LSS_Pos | 2u << FDCAN_RXGFC_ANFS_Pos | 2u << FDCAN_RXGFC_ANFE_Pos |
                  FDCAN_RXGFC_RRFS | FDCAN_RXGFC_RRFE;
  FDCAN1->TXBC = 0;  // FIFO order
  FDCAN1->CCCR &= ~FDCAN_CCCR_INIT;
}
bool canSend(const CanFrame& f) {
  const uint32_t s = FDCAN1->TXFQS;
  if (s & FDCAN_TXFQS_TFQF) return false;
  const uint32_t i = (s & FDCAN_TXFQS_TFQPI) >> FDCAN_TXFQS_TFQPI_Pos;
  volatile uint32_t* e = canRam(kTxFifo + i * kElement);
  uint32_t w[2];
  std::memcpy(w, f.data, 8);
  e[0] = static_cast<uint32_t>(f.id) << 18;
  e[1] = static_cast<uint32_t>(f.len) << 16;
  e[2] = w[0], e[3] = w[1];
  FDCAN1->TXBAR = 1u << i;
  return true;
}
bool canReceive(CanFrame& f) {
  const uint32_t s = FDCAN1->RXF0S;
  if (!(s & FDCAN_RXF0S_F0FL)) return false;
  const uint32_t i = (s & FDCAN_RXF0S_F0GI) >> FDCAN_RXF0S_F0GI_Pos;
  volatile uint32_t* e = canRam(kRxFifo0 + i * kElement);
  const uint32_t w[2] = {e[2], e[3]};
  f.id = static_cast<uint16_t>(e[0] >> 18 & 0x7FF);
  const uint32_t len = e[1] >> 16 & 15;
  f.len = static_cast<uint8_t>(len > 8 ? 8 : len);
  std::memcpy(f.data, w, 8);
  FDCAN1->RXF0A = i;
  return true;
}
void canAbort() { FDCAN1->TXBCR = 7; }
void canRecover() {
  if (FDCAN1->PSR & FDCAN_PSR_BO) FDCAN1->CCCR &= ~FDCAN_CCCR_INIT;
}

const void* flashData() { return reinterpret_cast<const void*>(kSettingsAddr); }
void flashSave(const void* data, uint32_t bytes) {  // stalls for about 25 ms
  auto wait = [] { while (FLASH->SR & FLASH_SR_BSY) {} };
  __disable_irq();
  if (FLASH->CR & FLASH_CR_LOCK) FLASH->KEYR = 0x45670123, FLASH->KEYR = 0xCDEF89AB;
  wait();
  FLASH->SR = 0xC3FA;  // clear stale error flags
  FLASH->CR = FLASH_CR_PER | kSettingsPage << FLASH_CR_PNB_Pos;
  FLASH->CR |= FLASH_CR_STRT;
  wait();
  FLASH->CR = FLASH_CR_PG;
  const auto* src = static_cast<const uint8_t*>(data);
  for (uint32_t i = 0; i < bytes; i += 8) {
    uint32_t w[2] = {0xFFFFFFFF, 0xFFFFFFFF};
    std::memcpy(w, src + i, bytes - i < 8 ? bytes - i : 8);
    auto* dst = reinterpret_cast<volatile uint32_t*>(kSettingsAddr + i);
    dst[0] = w[0];
    __ISB();
    dst[1] = w[1];
    wait();
  }
  FLASH->CR = FLASH_CR_LOCK;
  FLASH->ACR &= ~FLASH_ACR_DCEN;  // the data cache still holds the erased page
  FLASH->ACR |= FLASH_ACR_DCRST;
  FLASH->ACR &= ~FLASH_ACR_DCRST;
  FLASH->ACR |= FLASH_ACR_DCEN;
  __enable_irq();
}

}  // namespace board

extern "C" {
void USART2_IRQHandler() {
  while (USART2->ISR & USART_ISR_RXNE_RXFNE) {
    const auto v = static_cast<uint8_t>(USART2->RDR);
    if (board::rx.used() < sizeof board::rx.buf) board::rx.put(v);
  }
}
void USB_LP_IRQHandler() { tud_int_handler(0); }
void USB_HP_IRQHandler() { tud_int_handler(0); }
void USBWakeUp_IRQHandler() { tud_int_handler(0); }
uint32_t tusb_time_millis_api() { return TIM2->CNT / 1000; }
uint32_t SystemCoreClock = 160000000;
}
