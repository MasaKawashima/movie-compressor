// STM32G431CBT6 peripherals of the robot-imu board. Pin map: hardware/gen_schematic.py, U1.
#pragma once
#include <cstdint>

namespace board {

void init();                      // clocks, pins, SPI, UART, timers, USB clock
void bootloaderIfRequested();     // call first in main()
[[noreturn]] void rebootToBootloader();
void ensureBootOptions();         // PB8 is CAN_RX and BOOT0: make the chip ignore the pin

uint32_t micros();                // wraps after 71 min
void delayUs(uint32_t us);
bool hseFailed();

void led(bool status, bool error);
bool button();
bool imuReady();                  // data-ready of sensor U10
void syncOutput(bool on);         // 12.5 Hz reference on IMU_SYNC; high-Z when off

struct ImuBus {                   // both SPI buses in parallel, 10 MHz, mode 3
  void transfer(int slot, const uint8_t* tx, uint8_t* top, uint8_t* bottom, int n);
  void delayUs(uint32_t us) { board::delayUs(us); }
};

void uartWrite(const uint8_t* data, int n);  // whole message or nothing
int uartRead();                              // -1 when empty
void uartPump();                             // call often

struct CanFrame {
  uint16_t id;
  uint8_t len;
  uint8_t data[8];
};
void canInit(uint16_t accept_id);
bool canSend(const CanFrame& f);  // false if the hardware FIFO is full
bool canReceive(CanFrame& f);
void canAbort();                  // drop pending frames (nobody acknowledges)
void canRecover();                // leave bus-off

void flashSave(const void* data, uint32_t bytes);  // last 2 KB page
const void* flashData();

}  // namespace board
