#include "console.h"

DualConsole Console;

void DualConsole::begin() {
  Serial.begin(CONSOLE_BAUD);
  Serial1.setTX(CONSOLE_UART_TX);
  Serial1.setRX(CONSOLE_UART_RX);
  Serial1.begin(CONSOLE_BAUD);
}

size_t DualConsole::write(uint8_t c) {
  Serial.write(c);
  Serial1.write(c);
  return 1;
}

size_t DualConsole::write(const uint8_t *buf, size_t n) {
  Serial.write(buf, n);
  Serial1.write(buf, n);
  return n;
}

int DualConsole::available() { return Serial.available() + Serial1.available(); }

int DualConsole::read() {
  if (Serial.available())  return Serial.read();
  if (Serial1.available()) return Serial1.read();
  return -1;
}
