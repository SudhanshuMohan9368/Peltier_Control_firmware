#pragma once
#include <Arduino.h>

// UART0 pins for the second console (matches the Raspberry Pi Debug Probe's
// UART header: probe RX -> GP0 (target TX), probe TX -> GP1 (target RX)).
constexpr uint8_t  CONSOLE_UART_TX = 0;
constexpr uint8_t  CONSOLE_UART_RX = 1;
constexpr uint32_t CONSOLE_BAUD    = 115200;

// Every print goes to both USB serial and UART0, and commands are accepted
// from either, so the same text protocol works over the USB port or over a
// debug-probe / USB-UART adapter when the USB port is unusable.
class DualConsole : public Print {
 public:
  void begin();
  size_t write(uint8_t c) override;
  size_t write(const uint8_t *buf, size_t n) override;
  int available();
  int read();
};

extern DualConsole Console;
